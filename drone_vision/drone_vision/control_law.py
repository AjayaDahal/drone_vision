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
Pure follow-me control law: no ROS or MAVLink imports, so it can be unit tested exhaustively.

Frame conventions (sign errors here are the most dangerous bug class, so they are explicit):

* Camera optical frame (PersonTracking x_m/y_m/z_m): x right, y DOWN, z forward, meters.
  Verified on the OAK-D with DepthAI 3.3 (a region at the top of the image has negative y).
* Velocity command frame = MAV_FRAME_BODY_NED as PX4 interprets it (yaw-aligned):
  vx forward, vy right, vz DOWN, m/s. Climbing therefore needs vz < 0.
* Yaw rate: positive = clockwise seen from above = turn right, rad/s.
* Internally vertical speed is computed as `up` (positive = climb) and converted with vz = -up
  in exactly one place (`FollowController.update`).
* PX4 local frame is NED; altitude above home = home_z - z (up positive).
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple


VERTICAL_MODES = ('altitude_hold', 'center_target')


@dataclass
class FollowParams:
    """Tunable follow behaviour; ROS parameters map 1:1 onto these fields."""

    target_distance_m: float = 2.0
    min_distance_m: float = 1.0
    distance_deadband_m: float = 0.2
    kp_forward: float = 0.6
    target_velocity_feedforward: float = 1.0
    range_rate_filter_tau_s: float = 0.6
    max_forward_speed_mps: float = 1.0
    max_backward_speed_mps: float = 1.0
    backoff_speed_mps: float = 0.5
    escape_climb_speed_mps: float = 0.4
    range_filter_alpha: float = 0.5
    range_outlier_gate_m: float = 1.5
    range_outlier_persist: int = 3

    kp_yaw: float = 1.5
    yaw_deadband_deg: float = 2.0
    max_yaw_rate_deg: float = 30.0

    vertical_mode: str = 'altitude_hold'
    target_altitude_m: float = 1.5
    kp_altitude: float = 0.8
    kp_vertical_image: float = 0.6
    max_vertical_speed_mps: float = 0.3

    min_altitude_m: float = 0.91
    max_altitude_m: float = 3.05
    envelope_margin_m: float = 0.15
    recovery_speed_mps: float = 0.25
    min_ground_clearance_m: float = 0.5

    geofence_radius_m: float = 30.0
    geofence_margin_m: float = 3.0

    max_accel_mps2: float = 1.0

    camera_hfov_deg: float = 69.0
    camera_pitch_deg: float = 0.0

    def validate(self) -> List[str]:
        """Return a list of human-readable problems; empty when the parameters are usable."""
        errors = []
        if self.vertical_mode not in VERTICAL_MODES:
            errors.append(f'vertical_mode must be one of {VERTICAL_MODES}')
        if not 0.0 < self.min_distance_m < self.target_distance_m:
            errors.append('need 0 < min_distance_m < target_distance_m')
        if not 0.0 <= self.min_altitude_m < self.max_altitude_m:
            errors.append('need 0 <= min_altitude_m < max_altitude_m')
        if 2.0 * self.envelope_margin_m >= self.max_altitude_m - self.min_altitude_m:
            errors.append('envelope_margin_m is too large for the altitude band')
        band_low = self.min_altitude_m + self.envelope_margin_m
        band_high = self.max_altitude_m - self.envelope_margin_m
        if not band_low <= self.target_altitude_m <= band_high:
            errors.append('target_altitude_m must lie inside the altitude band minus margins')
        if not 0.0 <= self.geofence_margin_m < self.geofence_radius_m:
            errors.append('need 0 <= geofence_margin_m < geofence_radius_m')
        if not 0.0 < self.range_filter_alpha <= 1.0:
            errors.append('range_filter_alpha must be in (0, 1]')
        if not 0.0 <= self.target_velocity_feedforward <= 1.0:
            errors.append('target_velocity_feedforward must be in [0, 1]')
        if self.range_rate_filter_tau_s < 0.0:
            errors.append('range_rate_filter_tau_s must be >= 0')
        if self.range_outlier_gate_m <= 0.0 or self.range_outlier_persist < 1:
            errors.append('need range_outlier_gate_m > 0 and range_outlier_persist >= 1')
        if self.escape_climb_speed_mps < 0.0:
            errors.append('escape_climb_speed_mps must be >= 0')
        if not 0.0 < self.camera_hfov_deg < 180.0:
            errors.append('camera_hfov_deg must be in (0, 180)')
        if not -90.0 <= self.camera_pitch_deg <= 90.0:
            errors.append('camera_pitch_deg must be in [-90, 90]')
        positive = (
            'kp_forward', 'max_forward_speed_mps', 'max_backward_speed_mps', 'backoff_speed_mps',
            'kp_yaw', 'max_yaw_rate_deg', 'kp_altitude', 'kp_vertical_image',
            'max_vertical_speed_mps', 'recovery_speed_mps', 'max_accel_mps2')
        for name in positive:
            if getattr(self, name) <= 0.0:
                errors.append(f'{name} must be > 0')
        return errors


@dataclass
class Target:
    """Latest observation of the locked person (see PersonTracking.msg)."""

    center_x: float
    center_y: float
    spatial_valid: bool
    x_m: float = 0.0
    y_m: float = 0.0
    z_m: float = 0.0
    stamp: Optional[float] = None  # receive time; repeated observations share a stamp


@dataclass
class Vehicle:
    """Vehicle state needed by the control law; None means unknown."""

    altitude_m: Optional[float] = None
    north_m: Optional[float] = None
    east_m: Optional[float] = None
    yaw_rad: Optional[float] = None
    ground_clearance_m: Optional[float] = None
    forward_speed_mps: Optional[float] = None


@dataclass
class VelocityCommand:
    """Body-frame velocity command in MAV_FRAME_BODY_NED (vz positive = DOWN)."""

    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0


@dataclass
class FollowDebug:
    range_m: Optional[float]
    bearing_rad: float


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def slew(target: float, current: float, max_delta: float) -> float:
    """Move `current` toward `target` by at most `max_delta` (acceleration limit)."""
    return current + clamp(target - current, -max_delta, max_delta)


def target_level_components(x_m: float, y_m: float, z_m: float,
                            camera_pitch_rad: float) -> Tuple[float, float, float]:
    """Rotate an optical-frame point into a level body frame: (forward, right, down)."""
    cos_p = math.cos(camera_pitch_rad)
    sin_p = math.sin(camera_pitch_rad)
    forward = z_m * cos_p - y_m * sin_p
    down = z_m * sin_p + y_m * cos_p
    return forward, x_m, down


def horizontal_range(target: Target, camera_pitch_rad: float) -> Optional[float]:
    """Horizontal (ground-plane) distance to the target, None when depth is unavailable."""
    if not target.spatial_valid or target.z_m <= 0.0:
        return None
    forward, right, _ = target_level_components(
        target.x_m, target.y_m, target.z_m, camera_pitch_rad)
    return math.hypot(forward, right)


def bearing_to_target(target: Target, params: FollowParams) -> float:
    """Horizontal angle to the target, radians, positive = target is to the right."""
    pitch = math.radians(params.camera_pitch_deg)
    if target.spatial_valid and target.z_m > 0.0:
        forward, right, _ = target_level_components(target.x_m, target.y_m, target.z_m, pitch)
        if forward > 0.05:
            return math.atan2(right, forward)
    half_fov = math.radians(params.camera_hfov_deg) / 2.0
    return math.atan((target.center_x - 0.5) * 2.0 * math.tan(half_fov))


def forward_speed(range_raw: Optional[float], range_filtered: Optional[float],
                  params: FollowParams, feedforward: float = 0.0) -> float:
    """
    Forward (+) / backward (-) speed that holds target_distance_m from the person.

    `feedforward` is the person's estimated radial ground speed (positive = moving away);
    without it a P controller trails a walking person by v / kp_forward.
    """
    if range_raw is None or range_filtered is None:
        return 0.0
    error = range_filtered - params.target_distance_m
    speed = feedforward
    if abs(error) > params.distance_deadband_m:
        speed += params.kp_forward * error
    if range_raw < params.min_distance_m:
        # Too close: retreat at least backoff_speed, never slower than the P-term asks for.
        speed = min(speed, -params.backoff_speed_mps)
    return clamp(speed, -params.max_backward_speed_mps, params.max_forward_speed_mps)


def yaw_rate_for_bearing(bearing_rad: float, params: FollowParams) -> float:
    if abs(bearing_rad) <= math.radians(params.yaw_deadband_deg):
        return 0.0
    max_rate = math.radians(params.max_yaw_rate_deg)
    return clamp(params.kp_yaw * bearing_rad, -max_rate, max_rate)


def nominal_up_speed(target: Target, vehicle: Vehicle, params: FollowParams) -> float:
    """Vertical speed before envelope enforcement, positive = climb."""
    if params.vertical_mode == 'center_target':
        # Person low in the image (center_y > 0.5) -> descend so the camera looks at them.
        up = -params.kp_vertical_image * (target.center_y - 0.5)
    else:
        if vehicle.altitude_m is None:
            return 0.0
        up = params.kp_altitude * (params.target_altitude_m - vehicle.altitude_m)
    limit = params.max_vertical_speed_mps
    return clamp(up, -limit, limit)


def apply_altitude_envelope(up: float, altitude_m: Optional[float],
                            ground_clearance_m: Optional[float],
                            params: FollowParams) -> float:
    """Force the vertical speed back inside [min_altitude_m, max_altitude_m]; climb = positive."""
    if altitude_m is None:
        return 0.0
    if altitude_m < params.min_altitude_m:
        up = max(up, params.recovery_speed_mps)
    elif altitude_m < params.min_altitude_m + params.envelope_margin_m:
        up = max(up, 0.0)
    if altitude_m > params.max_altitude_m:
        up = min(up, -params.recovery_speed_mps)
    elif altitude_m > params.max_altitude_m - params.envelope_margin_m:
        up = min(up, 0.0)
    if ground_clearance_m is not None and ground_clearance_m < params.min_ground_clearance_m:
        up = max(up, params.recovery_speed_mps)
    return up


def apply_geofence(vx: float, vy: float, vehicle: Vehicle,
                   params: FollowParams) -> Tuple[float, float]:
    """Remove the outward velocity component near/outside the geofence circle."""
    if vehicle.north_m is None or vehicle.east_m is None or vehicle.yaw_rad is None:
        return 0.0, 0.0
    distance = math.hypot(vehicle.north_m, vehicle.east_m)
    if distance < params.geofence_radius_m - params.geofence_margin_m or distance < 1e-6:
        return vx, vy
    cos_y = math.cos(vehicle.yaw_rad)
    sin_y = math.sin(vehicle.yaw_rad)
    v_north = cos_y * vx - sin_y * vy
    v_east = sin_y * vx + cos_y * vy
    r_north = vehicle.north_m / distance
    r_east = vehicle.east_m / distance
    outward = v_north * r_north + v_east * r_east
    if outward > 0.0:
        v_north -= outward * r_north
        v_east -= outward * r_east
    return cos_y * v_north + sin_y * v_east, -sin_y * v_north + cos_y * v_east


def clamp_hold_point(north_m: float, east_m: float, altitude_m: float,
                     params: FollowParams) -> Tuple[float, float, float]:
    """Keep a position-hold point inside the altitude band and the geofence."""
    altitude = clamp(altitude_m,
                     params.min_altitude_m + params.envelope_margin_m,
                     params.max_altitude_m - params.envelope_margin_m)
    radius = params.geofence_radius_m - params.geofence_margin_m
    distance = math.hypot(north_m, east_m)
    if distance > radius:
        scale = radius / distance
        north_m *= scale
        east_m *= scale
    return north_m, east_m, altitude


class FollowController:
    """Stateful wrapper: range filter + acceleration limits around the pure functions."""

    def __init__(self, params: FollowParams):
        errors = params.validate()
        if errors:
            raise ValueError('; '.join(errors))
        self.params = params
        self.reset()

    def reset(self) -> None:
        self.previous = VelocityCommand()
        self.range_filtered: Optional[float] = None
        self.range_rate: float = 0.0
        self.last_stamp: Optional[float] = None
        self.outlier_count = 0

    def _update_range(self, range_raw: Optional[float], dt_obs: float) -> None:
        """Update range + range-rate estimates from ONE new camera observation."""
        p = self.params
        if range_raw is None:
            self.range_filtered = None
            self.range_rate = 0.0
            self.outlier_count = 0
            return
        if self.range_filtered is None:
            self.range_filtered, self.range_rate, self.outlier_count = range_raw, 0.0, 0
            return
        if range_raw - self.range_filtered > p.range_outlier_gate_m:
            # A sudden jump AWAY (stereo depth hitting the background) would surge the drone
            # toward the person: ignore it unless it persists, then restart the estimate.
            self.outlier_count += 1
            if self.outlier_count >= p.range_outlier_persist:
                self.range_filtered, self.range_rate, self.outlier_count = range_raw, 0.0, 0
            return
        self.outlier_count = 0
        previous = self.range_filtered
        self.range_filtered += p.range_filter_alpha * (range_raw - self.range_filtered)
        raw_rate = (self.range_filtered - previous) / dt_obs
        gain = dt_obs / (p.range_rate_filter_tau_s + dt_obs)
        self.range_rate += gain * (raw_rate - self.range_rate)

    def target_radial_speed(self, vehicle: Vehicle, bearing: float) -> float:
        """Person's ground speed along the line of sight (positive = moving away)."""
        if self.range_filtered is None or vehicle.forward_speed_mps is None:
            return 0.0
        p = self.params
        speed = self.range_rate + vehicle.forward_speed_mps * math.cos(bearing)
        return clamp(p.target_velocity_feedforward * speed,
                     -p.max_backward_speed_mps, p.max_forward_speed_mps)

    def update(self, target: Target, vehicle: Vehicle,
               dt: float) -> Tuple[VelocityCommand, FollowDebug]:
        p = self.params
        dt = clamp(dt, 1e-3, 0.5)
        max_delta = p.max_accel_mps2 * dt

        range_raw = horizontal_range(target, math.radians(p.camera_pitch_deg))
        if target.stamp is None or target.stamp != self.last_stamp:
            dt_obs = dt
            if target.stamp is not None and self.last_stamp is not None:
                dt_obs = clamp(target.stamp - self.last_stamp, 1e-3, 1.0)
            self.last_stamp = target.stamp
            self._update_range(range_raw, dt_obs)
        known = [r for r in (range_raw, self.range_filtered) if r is not None]
        range_check = min(known) if known else None
        too_close = range_check is not None and range_check < p.min_distance_m

        bearing = bearing_to_target(target, p)
        yaw_rate = yaw_rate_for_bearing(bearing, p)

        feedforward = self.target_radial_speed(vehicle, bearing)
        vx = slew(forward_speed(range_check, self.range_filtered, p, feedforward),
                  self.previous.vx, max_delta)
        if too_close:
            vx = min(vx, 0.0)

        up = slew(nominal_up_speed(target, vehicle, p), -self.previous.vz, max_delta)
        if too_close:
            # Gain vertical separation as well as backing away; the envelope still caps it.
            up = max(up, p.escape_climb_speed_mps)
        up = apply_altitude_envelope(up, vehicle.altitude_m, vehicle.ground_clearance_m, p)

        vx, vy = apply_geofence(vx, 0.0, vehicle, p)

        vertical_limit = max(p.max_vertical_speed_mps, p.recovery_speed_mps)
        command = VelocityCommand(
            vx=clamp(vx, -p.max_backward_speed_mps, p.max_forward_speed_mps),
            vy=clamp(vy, -p.max_forward_speed_mps, p.max_forward_speed_mps),
            vz=-clamp(up, -vertical_limit, vertical_limit),
            yaw_rate=yaw_rate,
        )
        self.previous = command
        return command, FollowDebug(range_m=self.range_filtered, bearing_rad=bearing)
