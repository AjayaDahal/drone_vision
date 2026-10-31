#!/usr/bin/env python3
"""
mavlink_listener: receives the operator's target selection from QGC and republishes it.

The (custom) QGC build sends a MAVLink DEBUG_FLOAT_ARRAY named "TARGET" whose first four
floats are the selected box [x, y, w, h], normalized to [0, 1] with a top-left origin.
Valid selections are published on /vision/tracking_bbox for camera_node.
"""

import math
from typing import Optional, Sequence

from drone_vision.px4_link import open_connection
from drone_vision.ros_main import run
from drone_vision.target_selection import parse_roi
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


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

    def __init__(self):
        super().__init__('mavlink_listener')
        self.declare_parameter('mavlink_url', 'udpin:0.0.0.0:14560')
        self.declare_parameter('message_name', 'TARGET')
        self.url = str(self.get_parameter('mavlink_url').value)
        self.message_name = str(self.get_parameter('message_name').value)
        self.bbox_pub = self.create_publisher(Float32MultiArray, '/vision/tracking_bbox', 10)
        self.conn = open_connection(self.url)
        self.create_timer(0.05, self.poll)
        self.get_logger().info(
            f'Listening on {self.url} for DEBUG_FLOAT_ARRAY "{self.message_name}" selections')

    def poll(self) -> None:
        while True:
            msg = self.conn.recv_match(type='DEBUG_FLOAT_ARRAY', blocking=False)
            if msg is None:
                return
            roi = roi_from_debug_array(msg.name, list(msg.data), self.message_name)
            if roi is None:
                if decode_name(msg.name) == self.message_name:
                    self.get_logger().warning(f'Ignoring invalid selection {list(msg.data[:4])}')
                continue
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
