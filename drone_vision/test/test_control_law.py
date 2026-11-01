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

"""Unit tests for the pure follow-me control law (frame conventions and safety envelope)."""

import math

from drone_vision.control_law import (
    apply_altitude_envelope, apply_geofence, bearing_to_target, clamp_hold_point,
    FollowController, FollowParams, horizontal_range, Target, Vehicle)
import pytest

DT = 0.05


def person_ahead(distance, right=0.0, down=0.0, center_x=0.5, center_y=0.5):
    """Build a person observation in the camera optical frame (x right, y down, z forward)."""
    return Target(center_x=center_x, center_y=center_y, spatial_valid=True,
                  x_m=right, y_m=down, z_m=distance)


def mid_band(altitude=1.8, north=0.0, east=0.0, yaw=0.0):
    return Vehicle(altitude_m=altitude, north_m=north, east_m=east, yaw_rad=yaw)


def settle(target, vehicle, params=None, ticks=80):
    ctl = FollowController(params or FollowParams())
    cmd = None
    for _ in range(ticks):
        cmd, _ = ctl.update(target, vehicle, DT)
    return cmd


# ----------------------------------------------------------------- distance (audit C1)
def test_far_person_moves_drone_forward():
    assert settle(person_ahead(4.0), mid_band()).vx == pytest.approx(1.0)


def test_close_person_moves_drone_backward():
    cmd = settle(person_ahead(1.5), mid_band())
    assert cmd.vx == pytest.approx(-0.3, abs=1e-3)


def test_inside_min_distance_backs_off():
    vx = settle(person_ahead(0.8), mid_band()).vx
    assert vx <= -FollowParams().backoff_speed_mps


def test_backoff_is_never_weaker_than_just_outside_min_distance():
    just_outside = settle(person_ahead(1.05), mid_band()).vx
    just_inside = settle(person_ahead(0.95), mid_band()).vx
    assert just_inside <= just_outside < 0.0


def test_backoff_speed_applies_when_filtered_range_lags():
    ctl = FollowController(FollowParams())
    for _ in range(60):
        ctl.update(person_ahead(2.0), mid_band(), DT)
    for _ in range(40):
        cmd, _ = ctl.update(person_ahead(0.9), mid_band(), DT)
    assert cmd.vx <= -FollowParams().backoff_speed_mps


def test_inside_min_distance_never_moves_forward_even_mid_slew():
    ctl = FollowController(FollowParams())
    for _ in range(60):
        ctl.update(person_ahead(5.0), mid_band(), DT)
    cmd, _ = ctl.update(person_ahead(0.8), mid_band(), DT)
    assert cmd.vx <= 0.0


def test_deadband_holds_distance():
    assert settle(person_ahead(2.1), mid_band()).vx == 0.0


def test_unknown_depth_does_not_move_forward_or_back():
    target = Target(center_x=0.5, center_y=0.5, spatial_valid=False)
    assert settle(target, mid_band()).vx == 0.0


def test_acceleration_is_limited():
    ctl = FollowController(FollowParams())
    cmd, _ = ctl.update(person_ahead(5.0), mid_band(), DT)
    assert cmd.vx == pytest.approx(FollowParams().max_accel_mps2 * DT)


def walk(params, person_speed, seconds=30.0, obs_every=1):
    """
    Simulate a 1-D follow; the drone flies exactly the commanded vx.

    Returns (final gap, min gap).

    With obs_every > 1 the camera delivers a new (stamped) observation only every N control
    ticks, like the ~10 Hz tracker on USB 2 versus the 20 Hz control loop.
    """
    ctl = FollowController(params)
    drone, person, v_drone, min_gap = 0.0, 4.0, 0.0, math.inf
    target = None
    for tick in range(int(seconds / DT)):
        person += person_speed * DT
        vehicle = mid_band()
        vehicle.forward_speed_mps = v_drone
        if tick % obs_every == 0:
            target = person_ahead(person - drone)
            target.stamp = tick * DT
        cmd, _ = ctl.update(target, vehicle, DT)
        v_drone = cmd.vx
        drone += v_drone * DT
        min_gap = min(min_gap, person - drone)
    return person - drone, min_gap


def test_feedforward_removes_lag_behind_walking_person():
    gap, _ = walk(FollowParams(), 0.5)
    assert gap == pytest.approx(2.0, abs=0.25)


def test_feedforward_works_with_slower_camera_than_control_loop():
    gap, _ = walk(FollowParams(), 0.5, obs_every=2)
    assert gap == pytest.approx(2.0, abs=0.25)


def test_without_feedforward_p_control_trails_walking_person():
    gap, _ = walk(FollowParams(target_velocity_feedforward=0.0), 0.5)
    assert gap > 2.6


def test_feedforward_keeps_standoff_from_approaching_person():
    gap, min_gap = walk(FollowParams(), -0.5)
    assert gap == pytest.approx(2.0, abs=0.25)
    assert min_gap > 1.5


# ------------------------------------------------------------- yaw / centering (audit C3)
def test_centered_person_produces_no_yaw_and_no_strafe():
    cmd = settle(person_ahead(2.0), mid_band())
    assert cmd.yaw_rate == 0.0
    assert cmd.vy == 0.0


def test_person_to_the_right_turns_right():
    assert settle(person_ahead(2.0, right=0.5), mid_band()).yaw_rate > 0.0


def test_person_to_the_left_turns_left():
    assert settle(person_ahead(2.0, right=-0.5), mid_band()).yaw_rate < 0.0


def test_bbox_bearing_fallback_without_depth():
    target = Target(center_x=0.75, center_y=0.5, spatial_valid=False)
    bearing = bearing_to_target(target, FollowParams())
    assert 0.0 < bearing < math.radians(FollowParams().camera_hfov_deg / 2)


def test_yaw_rate_is_capped():
    cmd = settle(person_ahead(1.0, right=5.0), mid_band())
    assert cmd.yaw_rate == pytest.approx(math.radians(30.0))


# -------------------------------------------------------- vertical / envelope (audit C2)
def test_altitude_hold_climbs_when_low():
    assert settle(person_ahead(2.0), mid_band(altitude=1.2)).vz < 0.0


def test_altitude_hold_descends_when_high():
    assert settle(person_ahead(2.0), mid_band(altitude=2.5)).vz > 0.0


def test_below_floor_forces_climb():
    params = FollowParams(vertical_mode='center_target')
    low_in_image = person_ahead(2.0, center_y=0.95)
    assert settle(low_in_image, mid_band(altitude=0.5), params).vz <= -params.recovery_speed_mps


def test_below_takeoff_point_forces_climb():
    assert settle(person_ahead(2.0), mid_band(altitude=-0.2)).vz < 0.0


def test_above_ceiling_forces_descent():
    params = FollowParams(vertical_mode='center_target')
    high_in_image = person_ahead(2.0, center_y=0.05)
    assert settle(high_in_image, mid_band(altitude=3.3), params).vz >= params.recovery_speed_mps


def test_near_ground_forces_climb():
    vehicle = mid_band(altitude=1.8)
    vehicle.ground_clearance_m = 0.2
    assert settle(person_ahead(2.0), vehicle).vz < 0.0


def test_unknown_altitude_means_no_vertical_motion():
    assert settle(person_ahead(2.0), Vehicle(north_m=0.0, east_m=0.0, yaw_rad=0.0)).vz == 0.0


# --------------------------------------------- premortem: close approach / depth outliers
def test_escape_climb_when_person_too_close():
    cmd = settle(person_ahead(0.8), mid_band(altitude=1.5))
    assert cmd.vz < 0.0 and cmd.vx < 0.0


def test_escape_climb_never_exceeds_ceiling():
    cmd = settle(person_ahead(0.8), mid_band(altitude=2.95))
    assert cmd.vz >= 0.0


def stamped(distance, stamp):
    target = person_ahead(distance)
    target.stamp = stamp
    return target


def test_single_far_depth_outlier_does_not_surge_toward_person():
    ctl = FollowController(FollowParams())
    for i in range(60):
        ctl.update(stamped(2.0, i * DT), mid_band(), DT)
    cmd, debug = ctl.update(stamped(6.0, 60 * DT), mid_band(), DT)
    assert cmd.vx <= 0.05
    assert debug.range_m == pytest.approx(2.0, abs=0.05)


def test_persistent_far_jump_is_accepted():
    ctl = FollowController(FollowParams())
    for i in range(60):
        ctl.update(stamped(2.0, i * DT), mid_band(), DT)
    for i in range(60, 63):
        _, debug = ctl.update(stamped(6.0, i * DT), mid_band(), DT)
    assert debug.range_m == pytest.approx(6.0)


def test_sudden_close_reading_is_trusted_immediately():
    ctl = FollowController(FollowParams())
    for i in range(60):
        ctl.update(stamped(2.0, i * DT), mid_band(), DT)
    cmd, _ = ctl.update(stamped(0.7, 60 * DT), mid_band(), DT)
    assert cmd.vx <= 0.0 and cmd.vz < 0.0


def test_repeated_observation_does_not_update_range_rate():
    ctl = FollowController(FollowParams())
    ctl.update(stamped(3.0, 0.0), mid_band(), DT)
    ctl.update(stamped(2.9, 0.1), mid_band(), DT)
    rate = ctl.range_rate
    repeated = stamped(2.9, 0.1)
    for _ in range(5):
        ctl.update(repeated, mid_band(), DT)
    assert ctl.range_rate == rate


def test_margin_blocks_further_descent_near_floor():
    params = FollowParams()
    up = apply_altitude_envelope(-0.3, params.min_altitude_m + 0.05, None, params)
    assert up == 0.0


def test_center_target_mode_descends_for_low_person_inside_band():
    params = FollowParams(vertical_mode='center_target')
    assert settle(person_ahead(2.0, center_y=0.8), mid_band(altitude=2.0), params).vz > 0.0


# --------------------------------------------------------------------------- geofence
def test_geofence_removes_outward_motion():
    vx, vy = apply_geofence(1.0, 0.0, mid_band(north=29.0, yaw=0.0), FollowParams())
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(0.0, abs=1e-9)


def test_geofence_allows_inward_motion():
    vx, vy = apply_geofence(1.0, 0.0, mid_band(north=29.0, yaw=math.pi), FollowParams())
    assert vx == pytest.approx(1.0)


def test_geofence_keeps_tangential_component():
    vx, vy = apply_geofence(1.0, 0.0, mid_band(north=29.0, yaw=math.pi / 4), FollowParams())
    assert math.hypot(vx, vy) == pytest.approx(math.sqrt(0.5))


def test_unknown_position_stops_horizontal_motion():
    vehicle = Vehicle(altitude_m=1.8, yaw_rad=0.0)
    cmd = settle(person_ahead(4.0), vehicle)
    assert (cmd.vx, cmd.vy) == (0.0, 0.0)


# ------------------------------------------------------------------ geometry / helpers
def test_horizontal_range_ignores_height_difference():
    pitch = math.radians(30.0)
    forward, down = 2.0, 1.5
    z = forward * math.cos(pitch) + down * math.sin(pitch)
    y = -forward * math.sin(pitch) + down * math.cos(pitch)
    target = Target(center_x=0.5, center_y=0.5, spatial_valid=True, x_m=0.0, y_m=y, z_m=z)
    assert horizontal_range(target, pitch) == pytest.approx(2.0)


def test_slant_range_is_not_used():
    target = person_ahead(2.0, down=2.0)
    assert horizontal_range(target, 0.0) == pytest.approx(2.0)


def test_clamp_hold_point():
    params = FollowParams()
    north, east, alt = clamp_hold_point(40.0, 0.0, 5.0, params)
    assert north == pytest.approx(params.geofence_radius_m - params.geofence_margin_m)
    assert alt == pytest.approx(params.max_altitude_m - params.envelope_margin_m)


def test_invalid_params_are_rejected():
    with pytest.raises(ValueError):
        FollowController(FollowParams(target_altitude_m=10.0))
    assert FollowParams(vertical_mode='bogus').validate()
