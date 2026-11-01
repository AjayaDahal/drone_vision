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
MAVLink plumbing for talking to a PX4 autopilot.

Fixes over the original implementation:
* exactly one reader drains the connection (no competing recv_match callers);
* only messages from the locked autopilot (sysid/compid) update vehicle state, so QGC's own
  heartbeat (base_mode=MAV_MODE_MANUAL_ARMED) can no longer fake "armed" or link health;
* PX4 modes use the correct MAV_CMD_DO_SET_MODE encoding (param2=main, param3=sub);
* telemetry is requested with MAV_CMD_SET_MESSAGE_INTERVAL (PX4 ignores REQUEST_DATA_STREAM);
* ground clearance comes from DISTANCE_SENSOR (PX4 does not send TERRAIN_REPORT);
* battery_remaining == -1 is treated as unknown, and all timing uses a monotonic clock.
"""

from dataclasses import dataclass, field
import math
import os
import time
from typing import Callable, Dict, Optional, Tuple

from drone_vision.checks import decode_param_value
from pymavlink import mavutil

# PX4 speaks MAVLink 2. Select the v2 'common' dialect explicitly instead of relying on
# pymavlink's first-packet auto-detection (it starts in MAVLink 1 'ardupilotmega' otherwise).
os.environ['MAVLINK20'] = '1'
mavutil.set_dialect('common')
mavlink = mavutil.mavlink

PX4_MODES: Dict[str, Tuple[int, int]] = {
    'MANUAL': (1, 0),
    'ALTCTL': (2, 0),
    'POSCTL': (3, 0),
    'TAKEOFF': (4, 2),
    'HOLD': (4, 3),
    'MISSION': (4, 4),
    'RTL': (4, 5),
    'LAND': (4, 6),
    'ACRO': (5, 0),
    'OFFBOARD': (6, 0),
    'STABILIZED': (7, 0),
}
PX4_MAIN_MODE_AUTO = 4
PX4_MAIN_MODE_OFFBOARD = 6

TYPE_MASK_VELOCITY_YAW_RATE = (
    mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE)
TYPE_MASK_POSITION_YAW = (
    mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)

NON_AUTOPILOT_TYPES = frozenset((
    mavlink.MAV_TYPE_GCS, mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavlink.MAV_TYPE_GIMBAL,
    mavlink.MAV_TYPE_ADSB, mavlink.MAV_TYPE_CAMERA))

TELEMETRY_RATES_HZ = {
    mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 20.0,
    mavlink.MAVLINK_MSG_ID_ATTITUDE: 20.0,
    mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR: 10.0,
    mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2.0,
    mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2.0,
    mavlink.MAVLINK_MSG_ID_GPS_RAW_INT: 2.0,
    mavlink.MAVLINK_MSG_ID_HOME_POSITION: 1.0,
}


def decode_px4_mode(custom_mode: int) -> Tuple[int, int]:
    """Split HEARTBEAT.custom_mode into PX4 (main_mode, sub_mode)."""
    return (custom_mode >> 16) & 0xFF, (custom_mode >> 24) & 0xFF


def px4_mode_name(main_mode: int, sub_mode: int) -> str:
    for name, (main, sub) in PX4_MODES.items():
        if main == main_mode and (sub == sub_mode or main != PX4_MAIN_MODE_AUTO):
            return name
    return f'UNKNOWN({main_mode},{sub_mode})'


def set_mode_params(mode_name: str) -> Tuple[float, float, float]:
    """MAV_CMD_DO_SET_MODE params 1-3 for a PX4 mode (PX4 reads param2/param3 as uint8)."""
    main, sub = PX4_MODES[mode_name]
    return float(mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), float(main), float(sub)


def open_connection(url: str, baud: int = 921600, source_system: int = 1,
                    source_component: int = mavlink.MAV_COMP_ID_ONBOARD_COMPUTER):
    """Open a pymavlink connection using the MAVLink 2 'common' dialect selected above."""
    return mavutil.mavlink_connection(
        url, baud=baud, source_system=source_system, source_component=source_component,
        autoreconnect=True)


@dataclass
class VehicleState:
    """Autopilot state; every timestamp is monotonic seconds, None = never received."""

    sysid: Optional[int] = None
    compid: Optional[int] = None
    last_heartbeat: Optional[float] = None
    armed: bool = False
    main_mode: int = 0
    sub_mode: int = 0
    system_status: int = 0

    x: Optional[float] = None
    y: Optional[float] = None
    z: Optional[float] = None
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    last_local_position: Optional[float] = None
    yaw: Optional[float] = None
    last_attitude: Optional[float] = None

    home_x: Optional[float] = None
    home_y: Optional[float] = None
    home_z: Optional[float] = None

    battery_percent: Optional[float] = None
    battery_voltage: Optional[float] = None
    gps_fix_type: int = 0
    gps_satellites: int = 0
    landed_state: int = 0
    ground_clearance: Optional[float] = None
    last_ground_clearance: Optional[float] = None

    command_acks: Dict[int, Tuple[int, float]] = field(default_factory=dict)
    params: Dict[str, float] = field(default_factory=dict)
    position_jumps: int = 0

    @property
    def mode_name(self) -> str:
        return px4_mode_name(self.main_mode, self.sub_mode) if self.last_heartbeat else 'NONE'

    @property
    def offboard(self) -> bool:
        return self.last_heartbeat is not None and self.main_mode == PX4_MAIN_MODE_OFFBOARD

    @property
    def home_known(self) -> bool:
        return self.home_z is not None

    def altitude_above_home(self) -> Optional[float]:
        if self.z is None or self.home_z is None:
            return None
        return self.home_z - self.z

    def offset_from_home(self) -> Tuple[Optional[float], Optional[float]]:
        if self.x is None or self.home_x is None:
            return None, None
        return self.x - self.home_x, self.y - self.home_y


class Px4Link:
    """Single-reader MAVLink connection to one PX4 autopilot."""

    def __init__(self, connection, logger, clock: Callable[[], float] = time.monotonic,
                 target_system: int = 0, distance_sensor_max_age_s: float = 0.5):
        self.conn = connection
        self.log = logger
        self.clock = clock
        self.wanted_sysid = target_system
        self.distance_sensor_max_age_s = distance_sensor_max_age_s
        self.state = VehicleState()
        self._last_interval_request: Optional[float] = None

    @classmethod
    def open(cls, url: str, baud: int, source_system: int, source_component: int, logger,
             **kwargs) -> 'Px4Link':
        return cls(open_connection(url, baud, source_system, source_component), logger, **kwargs)

    # ------------------------------------------------------------------ receiving
    def poll(self, max_messages: int = 500) -> int:
        """Drain pending messages without blocking; returns how many were handled."""
        handled = 0
        while handled < max_messages:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                break
            handled += 1
            self.handle(msg)
        return handled

    def handle(self, msg) -> None:
        msg_type = msg.get_type()
        if msg_type == 'BAD_DATA':
            return
        src = (msg.get_srcSystem(), msg.get_srcComponent())
        if msg_type == 'HEARTBEAT':
            self._handle_heartbeat(msg, src)
            return
        if src != (self.state.sysid, self.state.compid):
            return
        handler = getattr(self, f'_on_{msg_type.lower()}', None)
        if handler is not None:
            handler(msg)

    def _is_autopilot_heartbeat(self, msg) -> bool:
        return (msg.autopilot != mavlink.MAV_AUTOPILOT_INVALID
                and msg.type not in NON_AUTOPILOT_TYPES)

    def _handle_heartbeat(self, msg, src) -> None:
        if not self._is_autopilot_heartbeat(msg):
            return
        if self.state.sysid is None:
            if self.wanted_sysid and src[0] != self.wanted_sysid:
                return
            self.state.sysid, self.state.compid = src
            self.log.info(f'Locked onto autopilot sysid={src[0]} compid={src[1]} '
                          f'(autopilot type {msg.autopilot})')
            if msg.autopilot != mavlink.MAV_AUTOPILOT_PX4:
                self.log.warning('Autopilot is not PX4; PX4 mode encodings will not apply')
        if src != (self.state.sysid, self.state.compid):
            return
        self.state.last_heartbeat = self.clock()
        self.state.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self.state.main_mode, self.state.sub_mode = decode_px4_mode(msg.custom_mode)
        self.state.system_status = msg.system_status

    def _on_local_position_ned(self, msg) -> None:
        now = self.clock()
        s = self.state
        if s.x is not None and s.last_local_position is not None:
            dt = now - s.last_local_position
            moved = math.sqrt((msg.x - s.x) ** 2 + (msg.y - s.y) ** 2 + (msg.z - s.z) ** 2)
            speed = max(math.sqrt(msg.vx ** 2 + msg.vy ** 2 + msg.vz ** 2), 5.0)
            if dt < 1.0 and moved > speed * dt + 1.0:
                # EKF reset / GPS glitch: the local frame jumped. Absolute setpoints captured
                # before the jump now point somewhere else.
                s.position_jumps += 1
                self.log.warning(f'Local position jumped {moved:.1f} m in {dt:.2f} s '
                                 '(estimator reset?)')
        s.x, s.y, s.z = msg.x, msg.y, msg.z
        s.vx, s.vy, s.vz = msg.vx, msg.vy, msg.vz
        s.last_local_position = now

    def _on_attitude(self, msg) -> None:
        self.state.yaw = msg.yaw
        self.state.last_attitude = self.clock()

    def _on_home_position(self, msg) -> None:
        if not all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            return
        if self.state.home_z is None or (msg.x, msg.y, msg.z) != (
                self.state.home_x, self.state.home_y, self.state.home_z):
            self.log.info(f'Home position (local NED): x={msg.x:.2f} y={msg.y:.2f} z={msg.z:.2f}')
        self.state.home_x, self.state.home_y, self.state.home_z = msg.x, msg.y, msg.z

    def _on_sys_status(self, msg) -> None:
        self.state.battery_percent = None if msg.battery_remaining < 0 else float(
            msg.battery_remaining)
        self.state.battery_voltage = None if msg.voltage_battery in (0, 65535) else (
            msg.voltage_battery / 1000.0)

    def _on_gps_raw_int(self, msg) -> None:
        self.state.gps_fix_type = msg.fix_type
        self.state.gps_satellites = msg.satellites_visible

    def _on_extended_sys_state(self, msg) -> None:
        self.state.landed_state = msg.landed_state

    def _on_distance_sensor(self, msg) -> None:
        if msg.orientation != mavlink.MAV_SENSOR_ROTATION_PITCH_270:
            return
        if msg.min_distance <= msg.current_distance <= msg.max_distance:
            self.state.ground_clearance = msg.current_distance / 100.0
            self.state.last_ground_clearance = self.clock()

    def _on_command_ack(self, msg) -> None:
        self.state.command_acks[msg.command] = (msg.result, self.clock())

    def _on_param_value(self, msg) -> None:
        name = msg.param_id.strip('\x00') if isinstance(msg.param_id, str) else (
            msg.param_id.decode('ascii', 'ignore').strip('\x00'))
        self.state.params[name] = decode_param_value(msg.param_value, msg.param_type)

    def request_params(self, names) -> None:
        """Ask the autopilot for specific parameters (answers arrive as PARAM_VALUE)."""
        if self.state.sysid is None:
            return
        system, component = self._target()
        for name in names:
            self.conn.mav.param_request_read_send(system, component, name.encode('ascii'), -1)

    # ------------------------------------------------------------------ queries
    def link_ok(self, timeout_s: float) -> bool:
        hb = self.state.last_heartbeat
        return hb is not None and self.clock() - hb <= timeout_s

    def local_position_fresh(self, max_age_s: float) -> bool:
        t = self.state.last_local_position
        return t is not None and self.clock() - t <= max_age_s

    def attitude_fresh(self, max_age_s: float) -> bool:
        t = self.state.last_attitude
        return t is not None and self.clock() - t <= max_age_s

    def ground_clearance(self) -> Optional[float]:
        t = self.state.last_ground_clearance
        if t is None or self.clock() - t > self.distance_sensor_max_age_s:
            return None
        return self.state.ground_clearance

    def ack_since(self, command: int, since: float) -> Optional[int]:
        """Return the result of the newest COMMAND_ACK for `command` received after `since`."""
        ack = self.state.command_acks.get(command)
        if ack is None or ack[1] < since:
            return None
        return ack[0]

    # ------------------------------------------------------------------ sending
    def _time_boot_ms(self) -> int:
        return int(self.clock() * 1000.0) & 0xFFFFFFFF

    def _target(self) -> Tuple[int, int]:
        return self.state.sysid or 0, self.state.compid or 0

    def send_heartbeat(self) -> None:
        self.conn.mav.heartbeat_send(
            mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, mavlink.MAV_STATE_ACTIVE)

    def request_telemetry(self, refresh_period_s: float = 30.0) -> None:
        """(Re)request the streams we depend on; PX4 ignores REQUEST_DATA_STREAM."""
        if self.state.sysid is None:
            return
        now = self.clock()
        if self._last_interval_request is not None and (
                now - self._last_interval_request < refresh_period_s):
            return
        self._last_interval_request = now
        system, component = self._target()
        for msg_id, rate_hz in TELEMETRY_RATES_HZ.items():
            self.conn.mav.command_long_send(
                system, component, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                float(msg_id), 1e6 / rate_hz, 0, 0, 0, 0, 0)

    def send_velocity_body(self, vx: float, vy: float, vz: float, yaw_rate: float) -> None:
        """Body-frame velocity (vz positive = DOWN) plus yaw rate (positive = clockwise)."""
        system, component = self._target()
        self.conn.mav.set_position_target_local_ned_send(
            self._time_boot_ms(), system, component, mavlink.MAV_FRAME_BODY_NED,
            TYPE_MASK_VELOCITY_YAW_RATE, 0.0, 0.0, 0.0, vx, vy, vz, 0.0, 0.0, 0.0, 0.0, yaw_rate)

    def send_position_local(self, x: float, y: float, z: float, yaw: float) -> None:
        """Absolute position + yaw setpoint in the PX4 local NED frame (true position hold)."""
        system, component = self._target()
        self.conn.mav.set_position_target_local_ned_send(
            self._time_boot_ms(), system, component, mavlink.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POSITION_YAW, x, y, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, yaw, 0.0)

    def request_mode(self, mode_name: str) -> float:
        """Send MAV_CMD_DO_SET_MODE; returns the send time for use with ack_since()."""
        param1, param2, param3 = set_mode_params(mode_name)
        system, component = self._target()
        sent_at = self.clock()
        self.conn.mav.command_long_send(
            system, component, mavlink.MAV_CMD_DO_SET_MODE, 0,
            param1, param2, param3, 0, 0, 0, 0)
        return sent_at

    def send_statustext(self, severity: int, text: str) -> None:
        """Operator-visible message (QGC shows STATUSTEXT from any component)."""
        self.conn.mav.statustext_send(severity, text[:50].encode('ascii', 'replace'))

    def close(self) -> None:
        try:
            self.conn.close()
        except Exception:  # noqa: BLE001 - best effort during shutdown
            pass
