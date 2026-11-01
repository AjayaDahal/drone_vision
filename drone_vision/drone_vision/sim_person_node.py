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
sim_person_node: synthetic OAK-D for SITL / bench tests of drone_control.

Projects a scripted walking person into a pinhole camera using the vehicle pose that
drone_control publishes on /drone_control/status, and publishes PersonTracking exactly like
camera_node does. Works with PX4 SITL (any multicopter) or fake_px4 - no Gazebo camera or
person model required.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from drone_vision.ros_main import run
from drone_vision_interfaces.msg import DroneControlStatus, PersonTracking
from rclpy.node import Node


@dataclass
class CameraModel:
    hfov_deg: float = 69.0
    vfov_deg: float = 54.5  # detector's 4:3 field of view (OAK-D RGB, YOLOv6n 512x384)
    pitch_deg: float = 0.0
    max_depth_m: float = 10.0
    max_detection_range_m: float = 12.0


@dataclass
class Observation:
    center_x: float
    center_y: float
    width: float
    height: float
    spatial_valid: bool
    x_m: float
    y_m: float
    z_m: float


def observe_person(drone_ned: Tuple[float, float, float], yaw: float,
                   person_ne: Tuple[float, float], ground_down: float, person_height_m: float,
                   cam: CameraModel) -> Optional[Observation]:
    """
    Camera-optical observation (x right, y down, z forward) of a standing person.

    Like a real detector, a partly framed person (e.g. only head and torso at close range)
    is still reported: the box is the visible part of the body, clipped to the image, and the
    spatial point is the body point at the box centre (DepthAI samples depth there).
    """
    rel_n = person_ne[0] - drone_ned[0]
    rel_e = person_ne[1] - drone_ned[1]
    forward = math.cos(yaw) * rel_n + math.sin(yaw) * rel_e
    right = -math.sin(yaw) * rel_n + math.cos(yaw) * rel_e
    pitch = math.radians(cam.pitch_deg)
    tan_h = math.tan(math.radians(cam.hfov_deg) / 2.0)
    tan_v = math.tan(math.radians(cam.vfov_deg) / 2.0)

    def to_camera(height_above_ground):
        rel_d = (ground_down - height_above_ground) - drone_ned[2]
        z = forward * math.cos(pitch) + rel_d * math.sin(pitch)
        y = -forward * math.sin(pitch) + rel_d * math.cos(pitch)
        return right, y, z

    head = to_camera(person_height_m)
    feet = to_camera(0.0)
    if min(head[2], feet[2]) <= 0.2:
        return None
    v_head = 0.5 + (head[1] / head[2]) / (2.0 * tan_v)
    v_feet = 0.5 + (feet[1] / feet[2]) / (2.0 * tan_v)
    top, bottom = max(0.0, v_head), min(1.0, v_feet)
    if bottom - top < 0.25 * (v_feet - v_head):
        return None
    frac = ((top + bottom) / 2.0 - v_head) / (v_feet - v_head)
    x, y, z = (h + frac * (f - h) for h, f in zip(head, feet))
    center_x = 0.5 + (x / z) / (2.0 * tan_h)
    if not 0.0 <= center_x <= 1.0:
        return None
    distance = math.sqrt(x * x + y * y + z * z)
    if distance > cam.max_detection_range_m:
        return None
    return Observation(
        center_x=center_x, center_y=(top + bottom) / 2.0,
        width=min(1.0, (0.5 / z) / (2.0 * tan_h)), height=bottom - top,
        spatial_valid=distance <= cam.max_depth_m, x_m=x, y_m=y, z_m=z)


def person_position(t: float, pattern: str, start: Tuple[float, float], speed: float,
                    path_length: float) -> Tuple[float, float]:
    """Scripted person position (north, east) at time t seconds."""
    if pattern == 'static' or speed <= 0.0:
        return start
    if pattern == 'line':
        period = 2.0 * path_length / speed
        phase = (t % period) * speed
        offset = phase if phase <= path_length else 2.0 * path_length - phase
        return start[0] + offset, start[1]
    if pattern == 'circle':
        radius = path_length / 2.0
        angle = t * speed / radius
        return (start[0] + radius * math.sin(angle), start[1] + radius * (1.0 - math.cos(angle)))
    raise ValueError(f'unknown pattern {pattern!r}')


class SimPersonNode(Node):

    def __init__(self):
        super().__init__('sim_person')
        params = {
            'pattern': 'line', 'person_start_north': 6.0, 'person_start_east': 0.0,
            'speed_mps': 0.6, 'path_length_m': 8.0, 'person_height_m': 1.7, 'start_delay_s': 10.0,
            'publish_rate_hz': 15.0, 'occlusion_every_s': 0.0, 'occlusion_duration_s': 2.0,
            'camera_hfov_deg': 69.0, 'camera_vfov_deg': 54.5, 'camera_pitch_deg': 0.0,
            'max_depth_m': 10.0, 'max_detection_range_m': 12.0,
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        g = self.get_parameter
        self.pattern = g('pattern').value
        self.start = (float(g('person_start_north').value), float(g('person_start_east').value))
        self.speed = float(g('speed_mps').value)
        self.path_length = float(g('path_length_m').value)
        self.person_height = float(g('person_height_m').value)
        self.start_delay = float(g('start_delay_s').value)
        self.occlusion_every = float(g('occlusion_every_s').value)
        self.occlusion_duration = float(g('occlusion_duration_s').value)
        self.camera = CameraModel(
            hfov_deg=float(g('camera_hfov_deg').value), vfov_deg=float(g('camera_vfov_deg').value),
            pitch_deg=float(g('camera_pitch_deg').value),
            max_depth_m=float(g('max_depth_m').value),
            max_detection_range_m=float(g('max_detection_range_m').value))
        person_position(0.0, self.pattern, self.start, self.speed, self.path_length)

        self.status = None
        self.t0 = self.get_clock().now()
        self.create_subscription(DroneControlStatus, '/drone_control/status', self.on_status, 10)
        self.pub = self.create_publisher(PersonTracking, '/vision/person_tracking', 10)
        self.create_timer(1.0 / float(g('publish_rate_hz').value), self.tick)
        self.get_logger().info(
            f'Synthetic person: pattern={self.pattern} start={self.start} speed={self.speed} m/s')

    def on_status(self, msg: DroneControlStatus) -> None:
        self.status = msg

    def tick(self) -> None:
        s = self.status
        pose = None if s is None else (s.x_ned, s.y_ned, s.z_ned, s.yaw_rad, s.altitude_m)
        if pose is None or not all(math.isfinite(v) for v in pose):
            return
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        moving_t = max(0.0, t - self.start_delay)
        person = person_position(moving_t, self.pattern, self.start, self.speed, self.path_length)
        ground_down = s.z_ned + s.altitude_m
        obs = observe_person((s.x_ned, s.y_ned, s.z_ned), s.yaw_rad, person, ground_down,
                             self.person_height, self.camera)
        occluded = (self.occlusion_every > 0.0
                    and (t % self.occlusion_every) < self.occlusion_duration)
        msg = PersonTracking()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'sim_camera_optical_frame'
        msg.track_id = 1
        if obs is None or occluded:
            msg.detected = False
        else:
            msg.detected = True
            msg.center_x, msg.center_y = obs.center_x, obs.center_y
            msg.width, msg.height = obs.width, obs.height
            msg.spatial_valid = obs.spatial_valid
            msg.x_m, msg.y_m, msg.z_m = obs.x_m, obs.y_m, obs.z_m
        self.pub.publish(msg)


def main(args=None):
    run(SimPersonNode, args)


if __name__ == '__main__':
    main()
