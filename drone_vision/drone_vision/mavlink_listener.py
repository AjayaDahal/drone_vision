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
mavlink_listener: receives the operator's target selection from QGC and republishes it.

The (custom) QGC build sends a MAVLink DEBUG_FLOAT_ARRAY named "TARGET" whose first four
floats are the selected box [x, y, w, h], normalized to [0, 1] with a top-left origin.
Valid selections are published on /vision/tracking_bbox for camera_node.

It also learns the ground station's IP from QGC's own HEARTBEAT (QGC sends one on every link)
and publishes it, latched, on /vision/gcs_host so camera_node can send the video there even
when the laptop's address changes in the field.
"""

import ipaddress
import math
import time
from typing import Optional, Sequence

from drone_vision.px4_link import mavlink, open_connection
from drone_vision.ros_main import run
from drone_vision.target_selection import parse_roi
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, String


def gcs_address(source) -> Optional[str]:
    """IP of a ground station that sent us MAVLink directly; None for loopback/unknown."""
    if not isinstance(source, tuple) or not source:
        return None
    try:
        ip = ipaddress.ip_address(source[0])
    except ValueError:
        return None
    if ip.is_loopback or ip.is_unspecified:
        return None
    return str(ip)


def latest_remote_sender(conn) -> Optional[str]:
    """
    Most recently heard non-loopback sender on a pymavlink UDP server connection.

    pymavlink's udpin connections record senders in `clients_last_alive` (they do not set
    `last_address`); traffic relayed by mavlink-router arrives from 127.0.0.1 and is skipped.
    """
    alive = getattr(conn, 'clients_last_alive', None) or {}
    remote = [(seen, addr) for addr, seen in alive.items() if gcs_address(addr)]
    if not remote:
        return gcs_address(getattr(conn, 'last_address', None))
    return gcs_address(max(remote)[1])


def decode_name(raw) -> str:
    if isinstance(raw, bytes):
        raw = raw.decode('utf-8', errors='ignore')
    return str(raw).strip('\x00').strip()


def roi_from_debug_array(name, data: Sequence[float], expected_name: str) -> Optional[list]:
    """Return a validated [x, y, w, h] from a DEBUG_FLOAT_ARRAY, or None."""
    if decode_name(name) != expected_name or len(data) < 4:
        return None
    if not all(math.isfinite(v) for v in data[:4]):
        return None
    roi = parse_roi(data[:4])
    return None if roi is None else [float(v) for v in roi]


class MavlinkListenerNode(Node):

    def __init__(self, clock=time.monotonic, **node_kwargs):
        super().__init__('mavlink_listener', **node_kwargs)
        self.clock = clock
        self.declare_parameter('mavlink_url', 'udpin:0.0.0.0:14560')
        self.declare_parameter('message_name', 'TARGET')
        self.url = str(self.get_parameter('mavlink_url').value)
        self.message_name = str(self.get_parameter('message_name').value)
        self.bbox_pub = self.create_publisher(Float32MultiArray, '/vision/tracking_bbox', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gcs_pub = self.create_publisher(String, '/vision/gcs_host', latched)
        self.gcs_host = None
        self.last_roi = None
        self.conn = open_connection(self.url)
        self.create_timer(0.05, self.poll)
        self.get_logger().info(
            f'Listening on {self.url} for DEBUG_FLOAT_ARRAY "{self.message_name}" selections')

    def _learn_gcs(self) -> None:
        host = latest_remote_sender(self.conn)
        if host and host != self.gcs_host:
            self.gcs_host = host
            self.gcs_pub.publish(String(data=host))
            self.get_logger().info(f'Ground station is at {host}; video will be sent there')

    def poll(self) -> None:
        while True:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                return
            kind = msg.get_type()
            if kind == 'HEARTBEAT' and msg.type == mavlink.MAV_TYPE_GCS:
                self._learn_gcs()
            if kind != 'DEBUG_FLOAT_ARRAY':
                continue
            roi = roi_from_debug_array(msg.name, list(msg.data), self.message_name)
            if roi is None:
                if decode_name(msg.name) == self.message_name:
                    self.get_logger().warning(f'Ignoring invalid selection {list(msg.data[:4])}')
                continue
            self._learn_gcs()
            now = self.clock()
            if self.last_roi is not None and self.last_roi[0] == roi and (
                    now - self.last_roi[1] < 1.0):
                continue  # the same selection relayed over a second path
            self.last_roi = (roi, now)
            self.bbox_pub.publish(Float32MultiArray(data=roi))
            self.get_logger().info('Target selection [{:.2f}, {:.2f}, {:.2f}, {:.2f}] '
                                   'forwarded to camera_node'.format(*roi))

    def destroy_node(self):
        try:
            self.conn.close()
        except Exception:  # best effort during shutdown
            pass
        super().destroy_node()


def main(args=None):
    run(MavlinkListenerNode, args)


if __name__ == '__main__':
    main()
