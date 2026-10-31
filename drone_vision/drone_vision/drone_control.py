#!/usr/bin/env python3
"""
drone_control: follow the operator-selected person with a PX4 multicopter over MAVLink.

Safety model (details in docs/SAFETY.md):
* The vehicle is only moved while ALL hold: tracking enabled via /vision/enable_tracking,
  autopilot link alive, armed, PX4 in OFFBOARD (engaged by the pilot), no pending failsafe.
* While armed with a live link, exactly one setpoint is streamed per control tick (PX4
  proof-of-life). In OFFBOARD without a fresh target the vehicle holds a fixed position;
  outside OFFBOARD the stream is zero velocity, which PX4 ignores until OFFBOARD is engaged.
* Mode changes are only ever requested while the vehicle is in OFFBOARD, i.e. while this node
  is in control, so RTL/Land/missions/pilot inputs are never overridden.
* Leaving OFFBOARD (pilot or PX4 failsafe) disables tracking; re-enable with the service.
* Failsafes (only while in control) switch PX4 to `failsafe_mode` (default HOLD) using the
  correct DO_SET_MODE encoding, retrying until PX4 leaves OFFBOARD.
"""

import dataclasses
import math
import time
from typing import Optional

from drone_vision.control_law import (
    clamp_hold_point, FollowController, FollowParams, Target, Vehicle, VelocityCommand)
from drone_vision.px4_link import mavlink, Px4Link
from drone_vision.ros_main import run
from drone_vision_interfaces.msg import DroneControlStatus, PersonTracking
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_srvs.srv import SetBool

FAILSAFE_MODES = ('HOLD', 'POSCTL', 'LAND', 'RTL')
NAN = float('nan')


def _or_nan(value: Optional[float]) -> float:
    return NAN if value is None else float(value)


class DroneControlNode(Node):

    def __init__(self, link: Optional[Px4Link] = None, clock=time.monotonic, **node_kwargs):
        super().__init__('drone_control', **node_kwargs)
        self.clock = clock
        self._declare_parameters()
        self.params = self._read_follow_params()
        self.controller = FollowController(self.params)

        p = self.get_parameter
        self.link_timeout_s = float(p('link_timeout_s').value)
        self.telemetry_timeout_s = float(p('telemetry_timeout_s').value)
        self.target_timeout_s = float(p('target_timeout_s').value)
        self.target_lost_timeout_s = float(p('target_lost_timeout_s').value)
        self.altitude_violation_margin_m = float(p('altitude_violation_margin_m').value)
        self.battery_warn_percent = float(p('battery_warn_percent').value)
        self.battery_critical_percent = float(p('battery_critical_percent').value)
        self.require_gps = bool(p('require_gps').value)
        self.min_gps_fix_type = int(p('min_gps_fix_type').value)
        self.min_gps_satellites = int(p('min_gps_satellites').value)
        self.failsafe_mode = str(p('failsafe_mode').value).upper()
        if self.failsafe_mode not in FAILSAFE_MODES:
            raise ValueError(f'failsafe_mode must be one of {FAILSAFE_MODES}')
        self.authority_speed_margin = float(p('authority_speed_margin_mps').value)
        self.authority_vertical_margin = float(p('authority_vertical_margin_mps').value)

        if link is None:
            url = str(p('mavlink_url').value)
            self.get_logger().info(f'Opening MAVLink connection {url}')
            link = Px4Link.open(
                url, int(p('mavlink_baud').value), int(p('mavlink_source_system').value),
                int(p('mavlink_source_component').value), self.get_logger(), clock=clock,
                target_system=int(p('target_system').value))
        self.link = link

        self.enabled = False
        self.state_name = 'DISABLED'
        self.last_event = ''
        self.was_offboard = False
        self.hold_point = None
        self.pending_failsafe = None
        self.observation = None
        self.acquired = False
        self.lost_since = None
        self.last_tick = None
        self.last_cmd: Optional[VelocityCommand] = None
        self.last_range = None
        self.last_bearing = None
        self.battery_unknown_warned = False

        self.create_subscription(
            PersonTracking, '/vision/person_tracking', self.on_person_tracking, 10)
        self.create_service(SetBool, '/vision/enable_tracking', self.on_enable_tracking)
        self.status_pub = self.create_publisher(DroneControlStatus, '/drone_control/status', 10)
        rate = float(p('control_rate_hz').value)
        self.create_timer(1.0 / rate, self.control_step)
        self.create_timer(1.0, self.on_heartbeat_timer)

        self.get_logger().info(
            f'drone_control ready: follow {self.params.target_distance_m:.1f} m, altitude band '
            f'{self.params.min_altitude_m:.2f}-{self.params.max_altitude_m:.2f} m, geofence '
            f'{self.params.geofence_radius_m:.0f} m, failsafe mode {self.failsafe_mode}. '
            'Tracking is DISABLED until /vision/enable_tracking is called.')

    # ------------------------------------------------------------------ parameters
    def _declare_parameters(self) -> None:
        any_type = ParameterDescriptor(dynamic_typing=True)
        defaults = {
            'mavlink_url': 'udpin:0.0.0.0:14540',
            'mavlink_baud': 921600,
            'mavlink_source_system': 1,
            'mavlink_source_component': mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
            'target_system': 0,
            'control_rate_hz': 20.0,
            'link_timeout_s': 2.0,
            'telemetry_timeout_s': 1.0,
            'target_timeout_s': 0.5,
            'target_lost_timeout_s': 15.0,
            'altitude_violation_margin_m': 0.5,
            'battery_warn_percent': 30.0,
            'battery_critical_percent': 20.0,
            'require_gps': True,
            'min_gps_fix_type': 3,
            'min_gps_satellites': 6,
            'failsafe_mode': 'HOLD',
            'authority_speed_margin_mps': 1.0,
            'authority_vertical_margin_mps': 0.6,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, any_type)
        for f in dataclasses.fields(FollowParams):
            self.declare_parameter(f.name, f.default, any_type)

    def _read_follow_params(self) -> FollowParams:
        values = {}
        for f in dataclasses.fields(FollowParams):
            raw = self.get_parameter(f.name).value
            values[f.name] = str(raw) if isinstance(f.default, str) else float(raw)
        params = FollowParams(**values)
        errors = params.validate()
        if errors:
            raise ValueError('Invalid follow parameters: ' + '; '.join(errors))
        return params

    # ------------------------------------------------------------------ inputs
    def on_person_tracking(self, msg: PersonTracking) -> None:
        if not (0.0 <= msg.center_x <= 1.0 and 0.0 <= msg.center_y <= 1.0):
            self.get_logger().warning(
                f'Ignoring PersonTracking with invalid center ({msg.center_x}, {msg.center_y})',
                throttle_duration_sec=2.0)
            return
        spatial_valid = bool(msg.spatial_valid) and all(
            math.isfinite(v) for v in (msg.x_m, msg.y_m, msg.z_m)) and msg.z_m > 0.0
        target = Target(center_x=msg.center_x, center_y=msg.center_y,
                        spatial_valid=spatial_valid, x_m=msg.x_m, y_m=msg.y_m, z_m=msg.z_m)
        self.observation = (target, self.clock(), bool(msg.detected))

    def fresh_target(self) -> Optional[Target]:
        if self.observation is None:
            return None
        target, received, detected = self.observation
        if not detected or self.clock() - received > self.target_timeout_s:
            return None
        return target

    def on_enable_tracking(self, request, response):
        if not request.data:
            self.disable('disabled by operator')
            response.success, response.message = True, 'Tracking disabled'
            return response
        problems = self.preflight_problems()
        if problems:
            response.success = False
            response.message = 'Cannot enable tracking: ' + '; '.join(problems)
            self.get_logger().error(response.message)
            return response
        self.enabled = True
        self.acquired = False
        self.lost_since = None
        self.controller.reset()
        self.last_event = 'tracking enabled'
        response.success = True
        response.message = 'Tracking enabled' + (
            '' if self.link.state.offboard else
            ' - switch PX4 to OFFBOARD to hand over control')
        self.get_logger().info(response.message)
        self.notify(mavlink.MAV_SEVERITY_INFO, 'tracking enabled')
        return response

    def on_heartbeat_timer(self) -> None:
        self.link.send_heartbeat()
        self.link.request_telemetry()

    # ------------------------------------------------------------------ checks
    def vehicle(self) -> Vehicle:
        s = self.link.state
        fresh_pos = self.link.local_position_fresh(self.telemetry_timeout_s)
        fresh_att = self.link.attitude_fresh(self.telemetry_timeout_s)
        north, east = s.offset_from_home() if fresh_pos else (None, None)
        forward_speed = None
        if fresh_pos and fresh_att:
            forward_speed = math.cos(s.yaw) * s.vx + math.sin(s.yaw) * s.vy
        return Vehicle(
            altitude_m=s.altitude_above_home() if fresh_pos else None,
            north_m=north, east_m=east,
            yaw_rad=s.yaw if fresh_att else None,
            ground_clearance_m=self.link.ground_clearance(),
            forward_speed_mps=forward_speed)

    def gps_problem(self) -> Optional[str]:
        s = self.link.state
        if self.require_gps and (s.gps_fix_type < self.min_gps_fix_type
                                 or s.gps_satellites < self.min_gps_satellites):
            return f'GPS degraded (fix={s.gps_fix_type}, satellites={s.gps_satellites})'
        return None

    def preflight_problems(self) -> list:
        s = self.link.state
        p = self.params
        if not self.link.link_ok(self.link_timeout_s):
            return ['no HEARTBEAT from the autopilot']
        problems = []
        if not s.armed:
            problems.append('vehicle not armed')
        if s.landed_state == mavlink.MAV_LANDED_STATE_ON_GROUND:
            problems.append('vehicle is on the ground - take off first')
        if self.pending_failsafe is not None:
            problems.append('a failsafe mode change is still pending')
        v = self.vehicle()
        if v.yaw_rad is None or v.north_m is None:
            problems.append('no fresh local position/attitude telemetry or unknown home')
        elif not p.min_altitude_m <= v.altitude_m <= p.max_altitude_m:
            problems.append(f'altitude {v.altitude_m:.2f} m is outside the '
                            f'{p.min_altitude_m:.2f}-{p.max_altitude_m:.2f} m band')
        elif math.hypot(v.north_m, v.east_m) > p.geofence_radius_m - p.geofence_margin_m:
            problems.append('too close to or outside the geofence')
        battery = s.battery_percent
        if battery is not None and battery < self.battery_warn_percent:
            problems.append(f'battery {battery:.0f}% below {self.battery_warn_percent:.0f}%')
        gps = self.gps_problem()
        if gps:
            problems.append(gps)
        return problems

    def safety_violation(self) -> Optional[str]:
        """Hard limits checked every tick while the node is in control."""
        s = self.link.state
        p = self.params
        v = self.vehicle()
        if v.yaw_rad is None or v.north_m is None or v.altitude_m is None:
            return 'local position/attitude telemetry stale or home unknown'
        margin = self.altitude_violation_margin_m
        if not p.min_altitude_m - margin <= v.altitude_m <= p.max_altitude_m + margin:
            return f'altitude {v.altitude_m:.2f} m far outside the altitude band'
        if math.hypot(v.north_m, v.east_m) > p.geofence_radius_m:
            return f'outside the {p.geofence_radius_m:.0f} m geofence'
        if s.battery_percent is None:
            if not self.battery_unknown_warned:
                self.get_logger().warning('Autopilot reports battery level unknown (-1); '
                                          'relying on PX4 battery failsafes')
                self.battery_unknown_warned = True
        elif s.battery_percent < self.battery_critical_percent:
            return f'battery critical ({s.battery_percent:.0f}%)'
        return self.gps_problem()

    def authority_problem(self) -> Optional[str]:
        """
        Detect that PX4 or the pilot is flying the vehicle, not this node.

        PX4 only reports mode changes in its 1 Hz HEARTBEAT, so for up to a second after e.g.
        an RTL starts this node may still believe it is in OFFBOARD. Our commands are capped at
        max_*_speed, so a vehicle moving much faster is not following our setpoints and we must
        not issue mode changes (that would override PX4's own failsafe).
        """
        if not self.link.local_position_fresh(self.telemetry_timeout_s):
            return None
        s = self.link.state
        p = self.params
        horizontal = math.hypot(s.vx, s.vy)
        vertical = abs(s.vz)
        max_h = (max(p.max_forward_speed_mps, p.max_backward_speed_mps)
                 + self.authority_speed_margin)
        max_v = (max(p.max_vertical_speed_mps, p.recovery_speed_mps)
                 + self.authority_vertical_margin)
        if horizontal > max_h or vertical > max_v:
            return (f'vehicle moving {horizontal:.1f} m/s horizontally, {vertical:.1f} m/s '
                    'vertically - not following our setpoints')
        return None

    # ------------------------------------------------------------------ actions
    def notify(self, severity: int, text: str) -> None:
        self.link.send_statustext(severity, f'DV: {text}')

    def disable(self, reason: str) -> None:
        if self.enabled:
            self.get_logger().warning(f'Tracking disabled: {reason}')
            self.last_event = reason
            self.notify(mavlink.MAV_SEVERITY_WARNING, f'tracking off: {reason}')
        self.enabled = False
        self.controller.reset()
        self.lost_since = None

    def trigger_failsafe(self, reason: str) -> None:
        self.get_logger().error(f'FAILSAFE: {reason}')
        self.disable(f'failsafe: {reason}')
        self.last_event = f'FAILSAFE: {reason}'
        self.notify(mavlink.MAV_SEVERITY_CRITICAL, f'FAILSAFE {reason}')
        authority = self.authority_problem()
        if authority:
            self.get_logger().error(f'Not requesting a mode change: {authority}')
            return
        self.get_logger().error(f'Requesting PX4 {self.failsafe_mode}')
        self.pending_failsafe = {'reason': reason, 'sent_at': None, 'attempts': 0}
        self.service_failsafe()

    def service_failsafe(self) -> None:
        """Send/retry the failsafe mode request while PX4 is still in OFFBOARD."""
        pending = self.pending_failsafe
        now = self.clock()
        authority = self.authority_problem()
        if authority:
            self.get_logger().error(f'Abandoning mode request: {authority}')
            self.pending_failsafe = None
            return
        if pending['sent_at'] is not None:
            result = self.link.ack_since(mavlink.MAV_CMD_DO_SET_MODE, pending['sent_at'])
            if result not in (None, mavlink.MAV_RESULT_ACCEPTED):
                self.get_logger().error(
                    f'PX4 rejected {self.failsafe_mode} (MAV_RESULT {result}); holding '
                    'position in OFFBOARD - pilot must take over', throttle_duration_sec=2.0)
            # An accepted mode change only shows up in the next 1 Hz HEARTBEAT: wait for it.
            retry_after = 2.5 if result == mavlink.MAV_RESULT_ACCEPTED else 1.0
            if now - pending['sent_at'] < retry_after:
                return
        if pending['attempts'] >= 5:
            self.get_logger().error('PX4 did not leave OFFBOARD after 5 mode requests; holding '
                                    'position - pilot must take over', throttle_duration_sec=5.0)
            return
        pending['sent_at'] = self.link.request_mode(self.failsafe_mode)
        pending['attempts'] += 1

    def hold(self) -> None:
        """Position hold at a point captured when holding started (not zero-velocity drift)."""
        if self.hold_point is None:
            s = self.link.state
            v = self.vehicle()
            if v.yaw_rad is None or not self.link.local_position_fresh(self.telemetry_timeout_s):
                self.link.send_velocity_body(0.0, 0.0, 0.0, 0.0)
                return
            if s.home_known:
                north, east, alt = clamp_hold_point(v.north_m, v.east_m, v.altitude_m, self.params)
                self.hold_point = (s.home_x + north, s.home_y + east, s.home_z - alt, v.yaw_rad)
            else:
                self.hold_point = (s.x, s.y, s.z, v.yaw_rad)
        self.link.send_position_local(*self.hold_point)
        self.last_cmd = None

    # ------------------------------------------------------------------ main loop
    def control_step(self) -> None:
        now = self.clock()
        dt = 0.05 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        self.link.poll()
        self._step(now, dt)
        self.publish_status()

    def _set_state(self, name: str) -> None:
        if name != self.state_name:
            self.get_logger().info(f'State {self.state_name} -> {name}')
            self.state_name = name

    def _step(self, now: float, dt: float) -> None:
        s = self.link.state
        if not self.link.link_ok(self.link_timeout_s):
            self.disable('autopilot link lost - PX4 offboard-loss failsafe takes over')
            self.hold_point = None
            self._set_state('NO_LINK')
            return

        offboard = s.offboard
        if offboard and not self.was_offboard:
            self.get_logger().info('PX4 entered OFFBOARD')
            self.hold_point = None
            self.acquired = False
            self.lost_since = None
        elif self.was_offboard and not offboard:
            self.disable(f'PX4 left OFFBOARD (now {s.mode_name}) - pilot/PX4 has control')
            if self.pending_failsafe is not None:
                self.get_logger().info(f'Failsafe complete: PX4 is in {s.mode_name}')
            self.pending_failsafe = None
        self.was_offboard = offboard

        if not s.armed:
            self.disable('vehicle disarmed')
            self.hold_point = None
            self.pending_failsafe = None
            self._set_state('DISARMED')
            return

        if not offboard:
            self.hold_point = None
            self.link.send_velocity_body(0.0, 0.0, 0.0, 0.0)
            self.last_cmd = None
            self._set_state('NOT_IN_OFFBOARD' if self.enabled else 'DISABLED')
            return

        if self.pending_failsafe is not None:
            self.service_failsafe()
            self.hold()
            self._set_state('FAILSAFE')
            return

        if not self.enabled:
            self.hold()
            self._set_state('DISABLED')
            return

        authority = self.authority_problem()
        if authority:
            self.disable(f'{authority}; assuming PX4/pilot control')
            self.hold()
            self._set_state('DISABLED')
            return

        violation = self.safety_violation()
        if violation:
            self.trigger_failsafe(violation)
            self.hold()
            self._set_state('FAILSAFE')
            return

        target = self.fresh_target()
        if target is not None:
            if not self.acquired or self.lost_since is not None:
                self.get_logger().info('Target acquired - following')
            self.acquired = True
            self.lost_since = None
            self.hold_point = None
            cmd, debug = self.controller.update(target, self.vehicle(), dt)
            self.link.send_velocity_body(cmd.vx, cmd.vy, cmd.vz, cmd.yaw_rate)
            self.last_cmd = cmd
            self.last_range, self.last_bearing = debug.range_m, debug.bearing_rad
            self._set_state('TRACKING')
            return

        self.controller.reset()
        self.last_range = self.last_bearing = None
        if self.acquired:
            if self.lost_since is None:
                self.lost_since = now
                self.get_logger().warning('Target lost - holding position')
                self.notify(mavlink.MAV_SEVERITY_WARNING, 'target lost - holding position')
            elif now - self.lost_since > self.target_lost_timeout_s:
                self.trigger_failsafe(
                    f'target lost for more than {self.target_lost_timeout_s:.0f} s')
                self.hold()
                self._set_state('FAILSAFE')
                return
        self.hold()
        self._set_state('HOLD')

    def publish_status(self) -> None:
        s = self.link.state
        v = self.vehicle()
        msg = DroneControlStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'local_ned'
        msg.link_ok = self.link.link_ok(self.link_timeout_s)
        msg.armed = s.armed
        msg.flight_mode = s.mode_name
        msg.offboard = s.offboard
        msg.tracking_enabled = self.enabled
        msg.state = self.state_name
        msg.last_event = self.last_event
        msg.altitude_m = _or_nan(v.altitude_m)
        msg.distance_from_home_m = NAN if v.north_m is None else math.hypot(v.north_m, v.east_m)
        msg.battery_percent = -1.0 if s.battery_percent is None else s.battery_percent
        msg.ground_clearance_m = _or_nan(v.ground_clearance_m)
        msg.x_ned, msg.y_ned, msg.z_ned = _or_nan(s.x), _or_nan(s.y), _or_nan(s.z)
        msg.yaw_rad = _or_nan(s.yaw)
        msg.target_range_m = _or_nan(self.last_range)
        msg.target_bearing_rad = _or_nan(self.last_bearing)
        cmd = self.last_cmd
        msg.cmd_vx, msg.cmd_vy, msg.cmd_vz, msg.cmd_yaw_rate = (
            (cmd.vx, cmd.vy, cmd.vz, cmd.yaw_rate) if cmd else (NAN, NAN, NAN, NAN))
        self.status_pub.publish(msg)

    def destroy_node(self):
        # If we are flying the vehicle, hand it to PX4 explicitly instead of letting the
        # offboard-loss failsafe (COM_OBL_RC_ACT) pick an action after COM_OF_LOSS_T.
        try:
            s = self.link.state
            if (self.link.link_ok(self.link_timeout_s) and s.armed and s.offboard
                    and self.authority_problem() is None):
                self.link.request_mode(self.failsafe_mode)
                self.notify(mavlink.MAV_SEVERITY_WARNING, 'drone_control exiting')
                self.get_logger().warning(
                    f'Shutting down while in OFFBOARD: requested PX4 {self.failsafe_mode}')
        finally:
            self.link.close()
            super().destroy_node()


def main(args=None):
    run(DroneControlNode, args)


if __name__ == '__main__':
    main()
