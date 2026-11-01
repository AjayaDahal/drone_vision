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

"""Unit tests for the PX4 MAVLink link, using real MAVLink encoding/decoding (no network)."""

import math

from drone_vision.px4_link import (
    decode_px4_mode, mavlink, Px4Link, PX4_MODES, px4_mode_name, set_mode_params,
    TYPE_MASK_POSITION_YAW, TYPE_MASK_VELOCITY_YAW_RATE)
import pytest


class Sink:
    def __init__(self):
        self.data = bytearray()

    def write(self, buf):
        self.data.extend(buf)


class FakeConnection:
    """Stands in for a pymavlink connection: real encoder for TX, a queue for RX."""

    def __init__(self):
        self.sink = Sink()
        self.mav = mavlink.MAVLink(self.sink, srcSystem=1, srcComponent=191)
        self.rx = []

    def recv_match(self, blocking=False):
        return self.rx.pop(0) if self.rx else None

    def sent(self):
        parser = mavlink.MAVLink(None)
        msgs = parser.parse_buffer(bytes(self.sink.data)) or []
        self.sink.data.clear()
        return msgs

    def close(self):
        pass


class Logger:
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(text)

    warning = error = info


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def incoming(src_system, src_component, encode_name, *args):
    """Build an incoming message with a real header via pack/parse."""
    encoder = mavlink.MAVLink(None, srcSystem=src_system, srcComponent=src_component)
    buf = getattr(encoder, encode_name)(*args).pack(encoder)
    return mavlink.MAVLink(None).parse_buffer(buf)[0]


def px4_heartbeat(main, sub=0, armed=True, src=(1, 1)):
    base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
        mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    custom = (main << 16) | (sub << 24)
    return incoming(src[0], src[1], 'heartbeat_encode', mavlink.MAV_TYPE_QUADROTOR,
                    mavlink.MAV_AUTOPILOT_PX4, base, custom, mavlink.MAV_STATE_ACTIVE)


def qgc_heartbeat():
    return incoming(255, 190, 'heartbeat_encode', mavlink.MAV_TYPE_GCS,
                    mavlink.MAV_AUTOPILOT_INVALID, 192, 0, mavlink.MAV_STATE_ACTIVE)


@pytest.fixture
def link():
    conn = FakeConnection()
    return Px4Link(conn, Logger(), clock=Clock())


def feed(link, *msgs):
    link.conn.rx.extend(msgs)
    return link.poll()


# ---------------------------------------------------------------- mode encoding (audit C4)
def test_set_mode_params_match_px4_commander():
    assert set_mode_params('POSCTL') == (1.0, 3.0, 0.0)
    assert set_mode_params('HOLD') == (1.0, 4.0, 3.0)
    assert set_mode_params('OFFBOARD') == (1.0, 6.0, 0.0)


def test_request_mode_sends_uint8_compatible_params(link):
    feed(link, px4_heartbeat(6))
    link.request_mode('HOLD')
    cmd = [m for m in link.conn.sent() if m.get_type() == 'COMMAND_LONG'][-1]
    assert cmd.command == mavlink.MAV_CMD_DO_SET_MODE
    assert (cmd.param1, cmd.param2, cmd.param3) == (1.0, 4.0, 3.0)
    assert (cmd.target_system, cmd.target_component) == (1, 1)


def test_decode_px4_custom_mode_round_trip():
    for name, (main, sub) in PX4_MODES.items():
        assert px4_mode_name(*decode_px4_mode((main << 16) | (sub << 24))) == name


# ------------------------------------------------------------ heartbeat filtering (C7)
def test_qgc_heartbeat_is_ignored(link):
    feed(link, qgc_heartbeat())
    assert link.state.sysid is None
    assert not link.state.armed
    assert not link.link_ok(2.0)


def test_qgc_heartbeat_cannot_change_armed_state_after_lock(link):
    feed(link, px4_heartbeat(3, armed=False))
    feed(link, qgc_heartbeat())
    assert not link.state.armed


def test_autopilot_heartbeat_sets_state(link):
    feed(link, px4_heartbeat(6))
    assert (link.state.sysid, link.state.compid) == (1, 1)
    assert link.state.armed and link.state.offboard
    assert link.state.mode_name == 'OFFBOARD'
    assert link.link_ok(2.0)


def test_link_timeout_uses_monotonic_clock(link):
    feed(link, px4_heartbeat(6))
    link.clock.t += 2.5
    assert not link.link_ok(2.0)


def test_heartbeats_are_never_starved_by_other_traffic(link):
    msgs = []
    for i in range(50):
        msgs.extend(incoming(1, 1, 'attitude_encode', 0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0)
                    for _ in range(8))
        msgs.append(px4_heartbeat(6))
    feed(link, *msgs)
    assert link.state.last_heartbeat == link.clock.t
    assert link.state.yaw == pytest.approx(0.1)


def test_telemetry_from_other_components_is_ignored(link):
    feed(link, px4_heartbeat(6))
    feed(link, incoming(1, 154, 'local_position_ned_encode', 0, 9.0, 9.0, -9.0, 0, 0, 0))
    assert link.state.z is None


# ------------------------------------------------------------------- telemetry parsing
def test_altitude_and_home_offset(link):
    feed(link, px4_heartbeat(6),
         incoming(1, 1, 'home_position_encode', 0, 0, 0, 1.0, 2.0, -0.5,
                  [1, 0, 0, 0], 0, 0, 0),
         incoming(1, 1, 'local_position_ned_encode', 0, 4.0, 6.0, -2.5, 0, 0, 0))
    assert link.state.altitude_above_home() == pytest.approx(2.0)
    assert link.state.offset_from_home() == pytest.approx((3.0, 4.0))


def test_unknown_battery_is_not_zero(link):
    feed(link, px4_heartbeat(6),
         incoming(1, 1, 'sys_status_encode', 0, 0, 0, 0, 16800, -1, -1, 0, 0, 0, 0, 0, 0))
    assert link.state.battery_percent is None
    assert link.state.battery_voltage == pytest.approx(16.8)


def test_downward_distance_sensor_gives_ground_clearance(link):
    feed(link, px4_heartbeat(6),
         incoming(1, 1, 'distance_sensor_encode', 0, 10, 1200, 85, 0, 0,
                  mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0))
    assert link.ground_clearance() == pytest.approx(0.85)
    link.clock.t += 1.0
    assert link.ground_clearance() is None


def test_command_ack_is_tracked(link):
    feed(link, px4_heartbeat(6))
    sent_at = link.request_mode('HOLD')
    assert link.ack_since(mavlink.MAV_CMD_DO_SET_MODE, sent_at) is None
    feed(link, incoming(1, 1, 'command_ack_encode', mavlink.MAV_CMD_DO_SET_MODE,
                        mavlink.MAV_RESULT_ACCEPTED))
    assert link.ack_since(mavlink.MAV_CMD_DO_SET_MODE, sent_at) == mavlink.MAV_RESULT_ACCEPTED


# ---------------------------------------------------------------------- outgoing setpoints
def test_velocity_setpoint_encoding(link):
    feed(link, px4_heartbeat(6))
    link.send_velocity_body(0.5, 0.0, -0.2, 0.1)
    sp = link.conn.sent()[-1]
    assert sp.get_type() == 'SET_POSITION_TARGET_LOCAL_NED'
    assert sp.coordinate_frame == mavlink.MAV_FRAME_BODY_NED
    assert sp.type_mask == TYPE_MASK_VELOCITY_YAW_RATE == 1479
    assert not sp.type_mask & mavlink.POSITION_TARGET_TYPEMASK_FORCE_SET
    assert (sp.vx, sp.vy, sp.vz) == pytest.approx((0.5, 0.0, -0.2))
    assert sp.yaw_rate == pytest.approx(0.1)


def test_position_setpoint_encoding(link):
    feed(link, px4_heartbeat(6))
    link.send_position_local(1.0, 2.0, -1.8, math.pi / 2)
    sp = link.conn.sent()[-1]
    assert sp.coordinate_frame == mavlink.MAV_FRAME_LOCAL_NED
    assert sp.type_mask == TYPE_MASK_POSITION_YAW
    assert (sp.x, sp.y, sp.z) == pytest.approx((1.0, 2.0, -1.8))
    assert sp.yaw == pytest.approx(math.pi / 2)


def test_telemetry_requested_with_set_message_interval(link):
    feed(link, px4_heartbeat(6))
    link.request_telemetry()
    cmds = [m for m in link.conn.sent() if m.get_type() == 'COMMAND_LONG']
    assert cmds and all(c.command == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL for c in cmds)
    requested = {int(c.param1) for c in cmds}
    assert mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED in requested
    assert mavlink.MAVLINK_MSG_ID_HOME_POSITION in requested


def test_dialect_is_mavlink2_common():
    assert mavlink.WIRE_PROTOCOL_VERSION == '2.0'
    assert hasattr(mavlink, 'MAVLink_debug_float_array_message')


def test_px4_bytewise_int_param_is_decoded(link):
    import struct
    feed(link, px4_heartbeat(3))
    raw_int = struct.unpack('<f', struct.pack('<i', 2))[0]
    feed(link, incoming(1, 1, 'param_value_encode', b'GF_ACTION', raw_int,
                        mavlink.MAV_PARAM_TYPE_INT32, 1000, 1),
         incoming(1, 1, 'param_value_encode', b'GF_MAX_VER_DIST', 3.5,
                  mavlink.MAV_PARAM_TYPE_REAL32, 1000, 2))
    assert link.state.params == {'GF_ACTION': 2.0, 'GF_MAX_VER_DIST': 3.5}


def test_request_params_sends_param_request_read(link):
    feed(link, px4_heartbeat(3))
    link.request_params(['GF_ACTION'])
    req = link.conn.sent()[-1]
    assert req.get_type() == 'PARAM_REQUEST_READ'
    assert req.param_id == 'GF_ACTION' and req.param_index == -1


def test_position_jump_is_detected(link):
    feed(link, px4_heartbeat(6),
         incoming(1, 1, 'local_position_ned_encode', 0, 0.0, 0.0, -1.5, 0, 0, 0))
    link.clock.t += 0.05
    feed(link, incoming(1, 1, 'local_position_ned_encode', 0, 0.05, 0.0, -1.5, 1.0, 0, 0))
    assert link.state.position_jumps == 0
    link.clock.t += 0.05
    feed(link, incoming(1, 1, 'local_position_ned_encode', 0, 6.0, 0.0, -1.5, 1.0, 0, 0))
    assert link.state.position_jumps == 1


def test_companion_heartbeat_identifies_as_onboard_controller(link):
    link.send_heartbeat()
    hb = link.conn.sent()[-1]
    assert hb.type == mavlink.MAV_TYPE_ONBOARD_CONTROLLER
    assert hb.get_srcComponent() == 191
