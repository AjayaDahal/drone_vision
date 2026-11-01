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
Closed-loop tests of drone_control against a fake PX4 over real MAVLink/UDP.

The real DroneControlNode talks real MAVLink 2 over UDP (localhost) to FakePx4, observing a
synthetic person through the same projection sim_person_node uses. Time is simulated (shared
clock), so long flights run in seconds and results are repeatable.
"""

import math
import os
import socket
import time

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ.setdefault('ROS_DOMAIN_ID', '199')

from drone_vision.drone_control import DroneControlNode  # noqa: E402
from drone_vision.fake_px4 import FakePx4  # noqa: E402
from drone_vision.sim_person_node import CameraModel, observe_person  # noqa: E402
from drone_vision_interfaces.msg import PersonTracking  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402

HOLD_CMD = (1.0, 4.0, 3.0)


class SimClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def free_udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Flight:
    """One node + one fake vehicle + one synthetic person, stepped at 100 Hz sim time."""

    def __init__(self, px4_kwargs=None, **params):
        self.clock = SimClock()
        port = free_udp_port()
        settings = {'mavlink_url': f'udpin:127.0.0.1:{port}', 'target_lost_timeout_s': 3.0,
                    'monitor_pi_health': False}
        settings.update(params)
        self.node = DroneControlNode(
            clock=self.clock,
            parameter_overrides=[Parameter(k, value=v) for k, v in settings.items()])
        self.px4 = FakePx4(f'udpout:127.0.0.1:{port}', clock=self.clock, **(px4_kwargs or {}))
        self.person = [6.0, 0.0]
        self.person_velocity = (0.0, 0.0)
        self.person_visible = True
        self.camera_publishing = True
        self.camera = CameraModel()
        self.tick = 0
        self.reset_stats()

    def reset_stats(self):
        self.min_gap = math.inf
        self.alt_min, self.alt_max = math.inf, -math.inf
        self.max_home_distance = 0.0

    def gap(self):
        return math.hypot(self.person[0] - self.px4.north, self.person[1] - self.px4.east)

    def observe(self):
        msg = PersonTracking()
        msg.track_id = 1
        obs = observe_person((self.px4.north, self.px4.east, self.px4.down), self.px4.yaw,
                             tuple(self.person), 0.0, 1.7, self.camera)
        if obs is None or not self.person_visible:
            return msg
        msg.detected = True
        msg.center_x, msg.center_y, msg.width, msg.height = (
            obs.center_x, obs.center_y, obs.width, obs.height)
        msg.spatial_valid = obs.spatial_valid
        msg.x_m, msg.y_m, msg.z_m = obs.x_m, obs.y_m, obs.z_m
        return msg

    def run(self, seconds):
        dt = 0.01
        for _ in range(int(round(seconds / dt))):
            self.tick += 1
            self.clock.t += dt
            self.person[0] += self.person_velocity[0] * dt
            self.person[1] += self.person_velocity[1] * dt
            self.px4.step(dt)
            if self.tick % 7 == 0 and self.camera_publishing:
                self.node.on_person_tracking(self.observe())
            if self.tick % 5 == 0:
                time.sleep(0.0005)
                self.node.control_step()
            if self.tick % 100 == 0:
                self.node.on_heartbeat_timer()
            if self.px4.mode_name == 'OFFBOARD':
                self.min_gap = min(self.min_gap, self.gap())
                self.alt_min = min(self.alt_min, self.px4.altitude)
                self.alt_max = max(self.alt_max, self.px4.altitude)
                self.max_home_distance = max(self.max_home_distance,
                                             math.hypot(self.px4.north, self.px4.east))

    def enable(self, data=True):
        return self.node.on_enable_tracking(SetBool.Request(data=data), SetBool.Response())

    def start_tracking(self):
        self.run(2.0)
        response = self.enable()
        assert response.success, response.message
        assert self.px4.pilot_set_mode('OFFBOARD'), 'setpoint stream missing before OFFBOARD'
        self.run(1.5)

    def close(self):
        self.node.destroy_node()
        self.px4.conn.close()


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def flight_factory():
    flights = []

    def make(**kwargs):
        flight = Flight(**kwargs)
        flights.append(flight)
        return flight
    yield make
    for flight in flights:
        flight.close()


# ------------------------------------------------------------------- following
def test_follows_person_and_settles_at_target_distance(flight_factory):
    f = flight_factory(require_gps=True)
    f.start_tracking()
    f.reset_stats()
    f.run(25.0)
    assert f.node.state_name == 'TRACKING'
    assert f.gap() == pytest.approx(2.0, abs=0.35)
    assert f.min_gap > 1.0
    assert 0.91 <= f.alt_min and f.alt_max <= 3.05
    assert f.px4.mode_commands == []


def test_turns_to_face_person_off_to_the_side(flight_factory):
    f = flight_factory()
    f.person = [4.0, 2.0]
    f.start_tracking()
    f.run(15.0)
    bearing = math.atan2(f.person[1] - f.px4.east, f.person[0] - f.px4.north)
    assert abs(math.atan2(math.sin(bearing - f.px4.yaw), math.cos(bearing - f.px4.yaw))) < 0.1
    assert f.gap() == pytest.approx(2.0, abs=0.35)


def test_backs_away_from_approaching_person(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(20.0)
    f.reset_stats()
    f.person_velocity = (-0.5, 0.0)
    f.run(8.0)
    assert f.min_gap > 0.9
    assert f.px4.v_north < -0.3


def test_follows_person_walking_away(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(20.0)
    f.reset_stats()
    f.person_velocity = (0.6, 0.0)
    f.run(10.0)
    assert f.px4.v_north > 0.4
    assert f.node.state_name == 'TRACKING'
    assert 1.0 < f.gap() < 4.0


# -------------------------------------------------------------- envelope / fence
def test_altitude_hold_and_recovery_from_above_ceiling(flight_factory):
    # From 3.4 m the person at 2 m is below the camera's field of view, so the node holds
    # position (target lost); the clamped hold point must still bring it back into the band.
    f = flight_factory(target_lost_timeout_s=60.0)
    f.start_tracking()
    f.run(5.0)
    f.px4.down = -3.4
    f.run(10.0)
    assert f.px4.altitude <= 3.05
    assert f.px4.mode_commands == []


def test_recovers_upward_from_below_floor(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.down = -0.6
    f.run(6.0)
    assert f.px4.altitude >= 0.91


def test_soft_geofence_stops_at_boundary(flight_factory):
    f = flight_factory(geofence_radius_m=12.0, geofence_margin_m=2.0)
    f.start_tracking()
    f.person_velocity = (0.6, 0.0)
    f.run(20.0)
    assert f.person[0] > 15.0, 'person must walk past the fence'
    assert f.max_home_distance <= 12.0
    assert f.node.state_name == 'TRACKING'
    assert f.px4.mode_commands == []


def test_hard_geofence_violation_fails_safe_to_hold(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.px4.north = 31.0
    f.person = [37.0, 0.0]
    f.run(3.0)
    assert HOLD_CMD in f.px4.mode_commands
    assert f.px4.mode_name == 'HOLD'
    assert not f.node.enabled


# -------------------------------------------------------------- target loss
def test_target_loss_holds_position_then_fails_safe(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(10.0)
    f.person_visible = False
    f.run(0.5)
    hold_north = f.px4.north
    f.run(2.0)
    assert f.node.state_name == 'HOLD'
    assert f.px4.mode_name == 'OFFBOARD'
    assert abs(f.px4.north - hold_north) < 0.3
    f.run(2.0)
    assert f.px4.mode_commands == [HOLD_CMD]
    assert f.px4.mode_name == 'HOLD'
    assert not f.node.enabled
    assert any('FAILSAFE' in text for text in f.px4.status_texts)


def test_brief_loss_resumes_tracking(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(10.0)
    f.person_visible = False
    f.run(1.5)
    f.person_visible = True
    f.run(2.0)
    assert f.node.state_name == 'TRACKING'
    assert f.px4.mode_commands == []


# ---------------------------------------------------- authority / takeover / link
def test_pilot_takeover_disables_tracking(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.pilot_set_mode('POSCTL')
    f.run(2.0)
    assert not f.node.enabled
    assert f.node.state_name == 'DISABLED'


def test_never_overrides_px4_outside_offboard(flight_factory):
    """PX4 starts an RTL climb; the node learns the mode up to 1 s late (1 Hz HEARTBEAT)."""
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.mode = (4, 5)
    peak = 0.0
    for _ in range(80):
        f.run(0.1)
        peak = max(peak, f.px4.altitude)
    assert peak > 3.05 + 0.5, 'scenario must exceed the hard altitude limit'
    assert f.px4.mode_commands == []
    assert f.px4.mode_name == 'RTL'
    assert not f.node.enabled


def test_telemetry_loss_while_in_control_requests_hold(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.heartbeats_enabled = False
    f.run(4.0)
    assert f.node.state_name == 'NO_LINK'
    assert HOLD_CMD in f.px4.mode_commands
    assert f.px4.mode_name == 'HOLD'


def test_full_link_loss_leaves_px4_offboard_failsafe_in_charge(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.link_down = True
    f.run(4.0)
    assert f.node.state_name == 'NO_LINK'
    assert not f.node.enabled
    assert f.px4.mode_name == 'POSCTL'


def test_qgc_heartbeat_does_not_fake_armed_vehicle(flight_factory):
    f = flight_factory(px4_kwargs={'armed': False})
    f.px4.inject_gcs_heartbeat = True
    f.run(3.0)
    assert f.node.link.state.sysid == 1
    assert not f.node.link.state.armed
    response = f.enable()
    assert not response.success
    assert 'not armed' in response.message


def test_no_setpoints_streamed_while_disarmed(flight_factory):
    f = flight_factory(px4_kwargs={'armed': False})
    f.run(3.0)
    assert f.px4.setpoint_time is None
    assert not f.px4.pilot_set_mode('OFFBOARD')


# ------------------------------------------------------------- preflight checks
def test_enable_rejected_on_ground(flight_factory):
    f = flight_factory(px4_kwargs={'altitude_m': 0.0})
    f.run(3.0)
    response = f.enable()
    assert not response.success
    assert 'ground' in response.message


def test_enable_rejected_with_low_battery(flight_factory):
    f = flight_factory(px4_kwargs={'battery': 25.0})
    f.run(3.0)
    assert 'battery' in f.enable().message


def test_unknown_battery_does_not_block_or_fail_safe(flight_factory):
    f = flight_factory(px4_kwargs={'battery': None})
    f.start_tracking()
    f.run(5.0)
    assert f.node.state_name == 'TRACKING'
    assert f.px4.mode_commands == []


def test_enable_rejected_with_poor_gps(flight_factory):
    f = flight_factory(px4_kwargs={'gps_satellites': 4})
    f.run(3.0)
    assert 'GPS' in f.enable().message


def test_gps_requirement_can_be_disabled(flight_factory):
    f = flight_factory(require_gps=False, px4_kwargs={'gps_satellites': 0, 'gps_fix': 0})
    f.run(3.0)
    assert f.enable().success


# ------------------------------------------------------- premortem field-failure scenarios
def statustexts(f):
    return ' | '.join(f.px4.status_texts)


def test_offboard_switch_enables_tracking_without_ssh(flight_factory):
    f = flight_factory()
    f.run(2.0)
    assert f.px4.pilot_set_mode('OFFBOARD')
    f.run(3.0)
    assert f.node.enabled and f.node.state_name == 'TRACKING'
    assert 'tracking enabled' in statustexts(f)


def test_restarted_node_does_not_resume_control_of_vehicle_in_offboard(flight_factory):
    f = flight_factory()
    f.px4.mode = (6, 0)
    f.px4.setpoint = type('Hold', (), {'coordinate_frame': 8, 'vx': 0.0, 'vy': 0.0, 'vz': 0.0,
                                       'yaw_rate': 0.0})()
    f.px4.setpoint_time = f.clock.t
    f.run(4.0)
    assert f.px4.mode_name == 'OFFBOARD'
    assert not f.node.enabled and f.node.state_name == 'DISABLED'


def test_unsafe_px4_geofence_blocks_follow_mode(flight_factory):
    f = flight_factory()
    f.px4.params['GF_ACTION'] = (0, 6)
    f.run(3.0)
    response = f.enable()
    assert not response.success and 'GF_ACTION' in response.message
    assert f.px4.pilot_set_mode('OFFBOARD')
    f.run(2.0)
    assert not f.node.enabled
    assert 'not following' in statustexts(f)


def test_px4_safety_check_can_be_waived(flight_factory):
    f = flight_factory(require_px4_safety_params=False)
    f.px4.params['GF_ACTION'] = (0, 6)
    f.run(3.0)
    assert f.enable().success


def test_short_gust_does_not_switch_follow_off(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.v_east += 4.0
    doubted = False
    for _ in range(20):
        f.run(0.1)
        doubted = doubted or f.node.authority_doubt is not None
    assert doubted, 'the gust must trip the instantaneous authority check'
    assert f.node.enabled and f.node.state_name == 'TRACKING'


def test_sustained_overspeed_disables_without_mode_command(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.px4.disturbance = (3.0, 0.0, 0.0)
    f.run(2.0)
    assert not f.node.enabled
    assert f.px4.mode_commands == []


def test_estimator_position_jump_does_not_fly_vehicle_back(flight_factory):
    f = flight_factory(target_lost_timeout_s=60.0)
    f.start_tracking()
    f.run(5.0)
    f.person_visible = False
    f.run(1.0)
    f.px4.north += 6.0
    after_jump = f.px4.north
    f.run(3.0)
    assert abs(f.px4.north - after_jump) < 0.5
    assert 'position jump' in statustexts(f)


def test_offboard_outside_envelope_while_disabled_does_not_move(flight_factory):
    f = flight_factory(px4_kwargs={'altitude_m': 4.0})
    f.run(2.0)
    assert f.px4.pilot_set_mode('OFFBOARD')
    f.run(5.0)
    assert not f.node.enabled
    assert abs(f.px4.altitude - 4.0) < 0.1
    assert 'altitude' in statustexts(f)


def test_camera_offline_blocks_enable(flight_factory):
    f = flight_factory()
    f.camera_publishing = False
    f.run(3.0)
    response = f.enable()
    assert not response.success and 'camera' in response.message


def test_camera_dropout_while_tracking_holds_reports_and_fails_safe(flight_factory):
    f = flight_factory()
    f.start_tracking()
    f.run(5.0)
    f.camera_publishing = False
    f.run(2.5)
    assert f.node.state_name == 'HOLD'
    assert 'camera offline' in statustexts(f)
    f.run(2.0)
    assert HOLD_CMD in f.px4.mode_commands


def test_required_rangefinder_blocks_enable_without_sensor(flight_factory):
    f = flight_factory(require_rangefinder=True)
    f.run(3.0)
    assert 'rangefinder' in f.enable().message


def test_missing_rangefinder_warns_flat_ground_only(flight_factory):
    f = flight_factory()
    f.start_tracking()
    assert 'flat ground only' in statustexts(f)
