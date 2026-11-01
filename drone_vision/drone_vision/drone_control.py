#!/usr/bin/env python3

# Copyright 2026 Ajaya Dahal
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
drone_control: follow the operator-selected person with a PX4 multicopter over MAVLink.

Safety model (details in docs/SAFETY.md, failure analysis in docs/PREMORTEM.md):
* The vehicle is only moved while ALL hold: tracking enabled, autopilot link alive, armed,
  PX4 in OFFBOARD (engaged by the pilot), no pending failsafe, vehicle following our setpoints.
* Tracking is enabled by the pilot switching PX4 to OFFBOARD (enable_on_offboard) or by the
  /vision/enable_tracking service; both run the same pre-checks, including PX4's own safety
  parameters, camera liveness and (optionally) a rangefinder.
* While armed with a live link, exactly one setpoint is streamed per control tick (PX4
  proof-of-life). In OFFBOARD without a fresh target the vehicle holds a fixed position;
  outside OFFBOARD the stream is zero velocity, which PX4 ignores until OFFBOARD is engaged.
* Mode changes are only requested while this node is in control, so RTL/Land/missions and
  pilot inputs are never overridden; leaving OFFBOARD disables tracking.
"""

import dataclasses
import math
import shutil
import subprocess
import threading
import time
from typing import Optional

from drone_vision.checks import (
    evaluate_px4_params, pi_health_warnings, PX4_OPTIONAL_PARAMS, PX4_SAFETY_PARAMS)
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
        self.camera_timeout_s = float(p('camera_timeout_s').value)
        self.altitude_violation_margin_m = float(p('altitude_violation_margin_m').value)
        self.battery_warn_percent = float(p('battery_warn_percent').value)
        self.battery_critical_percent = float(p('battery_critical_percent').value)
        self.require_gps = bool(p('require_gps').value)
        self.min_gps_fix_type = int(p('min_gps_fix_type').value)
        self.min_gps_satellites = int(p('min_gps_satellites').value)
        self.require_rangefinder = bool(p('require_rangefinder').value)
        self.require_px4_safety_params = bool(p('require_px4_safety_params').value)
        self.enable_on_offboard = bool(p('enable_on_offboard').value)
        self.failsafe_mode = str(p('failsafe_mode').value).upper()
        if self.failsafe_mode not in FAILSAFE_MODES:
            raise ValueError(f'failsafe_mode must be one of {FAILSAFE_MODES}')
        self.authority_speed_margin = float(p('authority_speed_margin_mps').value)
        self.authority_vertical_margin = float(p('authority_vertical_margin_mps').value)
        self.authority_persistence_s = float(p('authority_persistence_s').value)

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
        self.mode_known = False
        self.was_offboard = False
        self.hold_point = None
        self.pending_failsafe = None
        self.observation = None
        self.last_camera_msg = None
        self.camera_down_notified = False
        self.acquired = False
        self.lost_since = None
        self.last_tick = None
        self.last_cmd: Optional[VelocityCommand] = None
        self.last_range = None
        self.last_bearing = None
        self.battery_unknown_warned = False
        self.authority_since = None
        self.authority_doubt: Optional[str] = None
        self.authority_lost: Optional[str] = None
        self.seen_position_jumps = 0
        self.px4_problems = [f"PX4 params not read yet: {', '.join(PX4_SAFETY_PARAMS)}"]
        self.px4_warnings = []
        self.last_px4_request = None
        self.health_warnings = []
        self.notified_health = []
        self.health_notified_at = None

        self.create_subscription(
            PersonTracking, '/vision/person_tracking', self.on_person_tracking, 10)
        self.create_service(SetBool, '/vision/enable_tracking', self.on_enable_tracking)
        self.status_pub = self.create_publisher(DroneControlStatus, '/drone_control/status', 10)
        rate = float(p('control_rate_hz').value)
        self.create_timer(1.0 / rate, self.control_step)
        self.create_timer(1.0, self.on_heartbeat_timer)

        self.health_stop = threading.Event()
        self.health_thread = None
        if bool(p('monitor_pi_health').value) and shutil.which('vcgencmd'):
            self.health_thread = threading.Thread(target=self._health_loop, daemon=True)
            self.health_thread.start()

        self.get_logger().info(
            f'drone_control ready: follow {self.params.target_distance_m:.1f} m, altitude band '
            f'{self.params.min_altitude_m:.2f}-{self.params.max_altitude_m:.2f} m, geofence '
            f'{self.params.geofence_radius_m:.0f} m, failsafe mode {self.failsafe_mode}. '
            + ('Switch PX4 to OFFBOARD to start following.' if self.enable_on_offboard else
               'Call /vision/enable_tracking, then switch PX4 to OFFBOARD.'))

    # ------------------------------------------------------------------ parameters
    def _declare_parameters(self) -> None:
        any_type = ParameterDescriptor(dynamic_typing=True)
        defaults = {
            'mavlink_url': 'udpin:127.0.0.1:14540',
            'mavlink_baud': 921600,
            'mavlink_source_system': 1,
            'mavlink_source_component': mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
            'target_system': 0,
            'control_rate_hz': 20.0,
            'link_timeout_s': 2.0,
            'telemetry_timeout_s': 1.0,
            'target_timeout_s': 0.5,
            'target_lost_timeout_s': 15.0,
            'camera_timeout_s': 2.0,
            'altitude_violation_margin_m': 0.5,
            'battery_warn_percent': 30.0,
            'battery_critical_percent': 20.0,
            'require_gps': True,
            'min_gps_fix_type': 3,
            'min_gps_satellites': 6,
            'require_rangefinder': False,
            'require_px4_safety_params': True,
            'enable_on_offboard': True,
            'failsafe_mode': 'HOLD',
            'authority_speed_margin_mps': 1.0,
            'authority_vertical_margin_mps': 0.6,
            'authority_persistence_s': 0.5,
            'monitor_pi_health': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, any_type)
        for f in dataclasses.fields(FollowParams):
            self.declare_parameter(f.name, f.default, any_type)

    def _read_follow_params(self) -> FollowParams:
        values = {}
        for f in dataclasses.fields(FollowParams):
            raw = self.get_parameter(f.name).value
            if isinstance(f.default, str):
                values[f.name] = str(raw)
            elif isinstance(f.default, int):
                values[f.name] = int(raw)
            else:
                values[f.name] = float(raw)
        params = FollowParams(**values)
        errors = params.validate()
        if errors:
            raise ValueError('Invalid follow parameters: ' + '; '.join(errors))
        return params

    # ------------------------------------------------------------------ inputs
    def on_person_tracking(self, msg: PersonTracking) -> None:
        now = self.clock()
        self.last_camera_msg = now
        if not (0.0 <= msg.center_x <= 1.0 and 0.0 <= msg.center_y <= 1.0):
            if msg.detected:
                self.get_logger().warning(
                    f'Ignoring PersonTracking with invalid center ({msg.center_x}, '
                    f'{msg.center_y})', throttle_duration_sec=2.0)
            self.observation = (None, now, False)
            return
        spatial_valid = bool(msg.spatial_valid) and all(
            math.isfinite(v) for v in (msg.x_m, msg.y_m, msg.z_m)) and msg.z_m > 0.0
        target = Target(center_x=msg.center_x, center_y=msg.center_y,
                        spatial_valid=spatial_valid, x_m=msg.x_m, y_m=msg.y_m, z_m=msg.z_m,
                        stamp=now)
        self.observation = (target, now, bool(msg.detected))

    def camera_alive(self) -> bool:
        return (self.last_camera_msg is not None
                and self.clock() - self.last_camera_msg <= self.camera_timeout_s)

    def fresh_target(self) -> Optional[Target]:
        if self.observation is None:
            return None
        target, received, detected = self.observation
        if target is None or not detected or self.clock() - received > self.target_timeout_s:
            return None
        return target

    def on_enable_tracking(self, request, response):
        if not request.data:
            self.disable('disabled by operator')
            response.success, response.message = True, 'Tracking disabled'
            return response
        response.success, response.message = self.try_enable('service')
        if response.success and not self.link.state.offboard:
            response.message += ' - switch PX4 to OFFBOARD to hand over control'
        return response

    def try_enable(self, source: str):
        problems = self.preflight_problems()
        if problems:
            message = 'Cannot enable tracking: ' + '; '.join(problems)
            self.get_logger().error(message)
            self.last_event = message
            self.notify(mavlink.MAV_SEVERITY_ERROR, f'not following: {problems[0]}')
            return False, message
        self.enabled = True
        self.acquired = False
        self.lost_since = None
        self.camera_down_notified = False
        self.controller.reset()
        self.last_event = f'tracking enabled ({source})'
        self.get_logger().info(f'Tracking enabled ({source})')
        self.notify(mavlink.MAV_SEVERITY_INFO, 'tracking enabled')
        if self.link.ground_clearance() is None:
            self.notify(mavlink.MAV_SEVERITY_WARNING, 'no rangefinder: flat ground only')
        for warning in self.px4_warnings:
            self.notify(mavlink.MAV_SEVERITY_WARNING, warning)
        return True, 'Tracking enabled'

    def on_heartbeat_timer(self) -> None:
        self.link.send_heartbeat()
        self.link.request_telemetry()
        self._refresh_px4_params()

    def _refresh_px4_params(self) -> None:
        if self.link.state.sysid is None:
            return
        now = self.clock()
        missing = any(name not in self.link.state.params for name in PX4_SAFETY_PARAMS)
        period = 2.0 if missing else 30.0
        if self.last_px4_request is None or now - self.last_px4_request >= period:
            self.last_px4_request = now
            self.link.request_params(PX4_SAFETY_PARAMS + PX4_OPTIONAL_PARAMS)
        problems, warnings = evaluate_px4_params(
            self.link.state.params, self.battery_critical_percent,
            self.params.geofence_radius_m, self.params.max_altitude_m)
        if (problems, warnings) != (self.px4_problems, self.px4_warnings) and not missing:
            for text in problems:
                self.get_logger().error(f'PX4 safety configuration: {text}')
            for text in warnings:
                self.get_logger().warning(f'PX4 safety configuration: {text}')
            if not problems and not warnings:
                self.get_logger().info('PX4 safety parameters verified')
        self.px4_problems, self.px4_warnings = problems, warnings

    def _health_loop(self) -> None:
        while not self.health_stop.wait(5.0):
            try:
                throttled = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True,
                                           text=True, timeout=3).stdout
            except (OSError, subprocess.SubprocessError):
                throttled = None
            try:
                with open('/sys/class/thermal/thermal_zone0/temp') as f:
                    temp = f.read()
            except OSError:
                temp = None
            self.health_warnings = pi_health_warnings(throttled, temp)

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
        if self.require_px4_safety_params and self.px4_problems:
            problems.extend(self.px4_problems)
        if not self.camera_alive():
            problems.append('camera_node is not publishing')
        if self.authority_doubt:
            problems.append('vehicle is moving faster than follow mode allows')
        v = self.vehicle()
        if v.yaw_rad is None or v.north_m is None:
            problems.append('no fresh local position/attitude telemetry or unknown home')
        elif not p.min_altitude_m <= v.altitude_m <= p.max_altitude_m:
            problems.append(f'altitude {v.altitude_m:.2f} m is outside the '
                            f'{p.min_altitude_m:.2f}-{p.max_altitude_m:.2f} m band')
        elif math.hypot(v.north_m, v.east_m) > p.geofence_radius_m - p.geofence_margin_m:
            problems.append('too close to or outside the geofence')
        if self.require_rangefinder and v.ground_clearance_m is None:
            problems.append('no downward rangefinder data')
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

    def update_authority(self, now: float) -> None:
        """
        Detect that PX4 or the pilot is flying the vehicle, not this node.

        PX4 only reports mode changes in its 1 Hz HEARTBEAT, so for up to a second after e.g.
        an RTL starts this node may still believe it is in OFFBOARD. Our commands are capped at
        max_*_speed, so a vehicle moving much faster is not following our setpoints:
        * authority_doubt (instantaneous) defers any mode request - never fight PX4;
        * authority_lost (persisting authority_persistence_s) disables tracking. The
          persistence keeps short gusts from switching follow mode off.
        """
        doubt = None
        if self.link.local_position_fresh(self.telemetry_timeout_s):
            s = self.link.state
            p = self.params
            horizontal = math.hypot(s.vx, s.vy)
            vertical = abs(s.vz)
            max_h = (max(p.max_forward_speed_mps, p.max_backward_speed_mps)
                     + self.authority_speed_margin)
            max_v = (max(p.max_vertical_speed_mps, p.recovery_speed_mps,
                         p.escape_climb_speed_mps) + self.authority_vertical_margin)
            if horizontal > max_h or vertical > max_v:
                doubt = (f'vehicle moving {horizontal:.1f} m/s horizontally, {vertical:.1f} m/s '
                         'vertically - not following our setpoints')
        if doubt is None:
            self.authority_since = None
        elif self.authority_since is None:
            self.authority_since = now
        self.authority_doubt = doubt
        persistent = doubt is not None and now - self.authority_since >= (
            self.authority_persistence_s)
        self.authority_lost = doubt if persistent else None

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
        if self.authority_lost:
            self.get_logger().error(f'Not requesting a mode change: {self.authority_lost}')
            return
        self.get_logger().error(f'Requesting PX4 {self.failsafe_mode}')
        self.pending_failsafe = {'reason': reason, 'sent_at': None, 'attempts': 0}
        self.service_failsafe()

    def service_failsafe(self) -> None:
        """Send/retry the failsafe mode request while PX4 is still in OFFBOARD."""
        pending = self.pending_failsafe
        now = self.clock()
        if self.authority_lost:
            self.get_logger().error(f'Abandoning mode request: {self.authority_lost}')
            self.pending_failsafe = None
            return
        if self.authority_doubt:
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

    def hold(self, clamp: bool) -> None:
        """
        Position hold at a point captured when holding started (not zero-velocity drift).

        clamp=True (node in control) pulls the point inside the altitude band and geofence;
        clamp=False holds exactly where the vehicle is, so engaging OFFBOARD while follow mode
        is disabled never moves the vehicle.
        """
        if self.hold_point is None:
            s = self.link.state
            v = self.vehicle()
            if v.yaw_rad is None or not self.link.local_position_fresh(self.telemetry_timeout_s):
                self.link.send_velocity_body(0.0, 0.0, 0.0, 0.0)
                return
            if clamp and s.home_known:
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
        self._report_health(now)
        self.publish_status()

    def _set_state(self, name: str) -> None:
        if name != self.state_name:
            self.get_logger().info(f'State {self.state_name} -> {name}')
            self.state_name = name

    def _report_health(self, now: float) -> None:
        warnings = list(self.health_warnings)
        repeat_due = self.health_notified_at is None or now - self.health_notified_at > 60.0
        if warnings and (warnings != self.notified_health or repeat_due):
            for text in warnings:
                self.get_logger().warning(f'Companion computer: {text}')
                self.notify(mavlink.MAV_SEVERITY_WARNING, f'Pi {text}')
            self.health_notified_at = now
        self.notified_health = warnings

    def _on_offboard_entered(self) -> None:
        self.hold_point = None
        self.acquired = False
        self.lost_since = None
        if self.enabled or self.enable_on_offboard:
            ok, _ = self.try_enable('OFFBOARD switch')
            if not ok:
                self.enabled = False

    def _step(self, now: float, dt: float) -> None:
        s = self.link.state
        if not self.link.link_ok(self.link_timeout_s):
            self.disable('autopilot link lost - PX4 offboard-loss failsafe takes over')
            self.hold_point = None
            self._set_state('NO_LINK')
            return
        self.update_authority(now)

        offboard = s.offboard
        if not self.mode_known:
            # The first HEARTBEAT is not a pilot action: never take control from it.
            self.mode_known = True
            self.was_offboard = offboard
            if offboard:
                self.get_logger().warning('Vehicle already in OFFBOARD at startup: holding '
                                          'position; re-engage OFFBOARD to start following')
        elif offboard and not self.was_offboard:
            self.get_logger().info('PX4 entered OFFBOARD')
            self._on_offboard_entered()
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

        if s.position_jumps != self.seen_position_jumps:
            self.seen_position_jumps = s.position_jumps
            if self.hold_point is not None:
                self.hold_point = None
                self.notify(mavlink.MAV_SEVERITY_WARNING, 'position jump: hold point reset')

        if not offboard:
            self.hold_point = None
            self.pending_failsafe = None
            self.link.send_velocity_body(0.0, 0.0, 0.0, 0.0)
            self.last_cmd = None
            self._set_state('NOT_IN_OFFBOARD' if self.enabled else 'DISABLED')
            return

        if self.pending_failsafe is not None:
            self.service_failsafe()
            self.hold(clamp=True)
            self._set_state('FAILSAFE')
            return

        if not self.enabled:
            self.hold(clamp=False)
            self._set_state('DISABLED')
            return

        if self.authority_lost:
            self.disable(f'{self.authority_lost}; assuming PX4/pilot control')
            self.hold(clamp=False)
            self._set_state('DISABLED')
            return

        violation = self.safety_violation()
        if violation:
            self.trigger_failsafe(violation)
            self.hold(clamp=True)
            self._set_state('FAILSAFE')
            return

        if not self.camera_alive():
            if not self.camera_down_notified:
                self.camera_down_notified = True
                self.get_logger().error('camera_node stopped publishing - holding position')
                self.notify(mavlink.MAV_SEVERITY_ERROR, 'camera offline - holding')
        else:
            self.camera_down_notified = False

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
                self.hold(clamp=True)
                self._set_state('FAILSAFE')
                return
        self.hold(clamp=True)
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
        msg.px4_config_ok = not self.px4_problems
        msg.px4_config_issues = '; '.join(self.px4_problems + self.px4_warnings)
        msg.camera_ok = self.camera_alive()
        msg.health_warnings = '; '.join(self.health_warnings)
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
        self.health_stop.set()
        # If we are flying the vehicle, hand it to PX4 explicitly instead of letting the
        # offboard-loss failsafe (COM_OBL_RC_ACT) pick an action after COM_OF_LOSS_T.
        try:
            s = self.link.state
            if (self.link.link_ok(self.link_timeout_s) and s.armed and s.offboard
                    and self.authority_doubt is None):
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
