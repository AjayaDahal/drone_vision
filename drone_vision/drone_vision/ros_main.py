"""Shared ROS entry point whose shutdown survives a second Ctrl-C."""

import rclpy
from rclpy.executors import ExternalShutdownException


def run(node_class, args=None) -> None:
    """
    Spin `node_class()` until shutdown, then clean up.

    `ros2 launch` forwards SIGINT to its children while the terminal also signals the whole
    process group, so a second interrupt often lands inside destroy_node(); swallow it.
    """
    rclpy.init(args=args)
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()
