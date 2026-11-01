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
