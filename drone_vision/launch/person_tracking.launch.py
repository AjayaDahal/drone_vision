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
Hardware launch: QGC target listener + OAK-D camera + PX4 follow controller + flight recorder.

Nodes are respawned if they exit (e.g. the OAK-D drops off USB). drone_control never
resumes control after a restart: the pilot must re-engage OFFBOARD.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    default_config = PathJoinSubstitution(
        [FindPackageShare('drone_vision'), 'config', 'drone_vision.yaml'])

    def node(executable, enabled_arg):
        return Node(package='drone_vision', executable=executable, name=executable,
                    output='screen', parameters=[config], respawn=True, respawn_delay=3.0,
                    condition=IfCondition(LaunchConfiguration(enabled_arg)))

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Parameter file for all drone_vision nodes'),
        DeclareLaunchArgument('listener', default_value='true',
                              description='Start mavlink_listener (QGC target selection)'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Start camera_node (OAK-D)'),
        DeclareLaunchArgument('control', default_value='true',
                              description='Start drone_control (PX4 follow controller)'),
        DeclareLaunchArgument('record', default_value='true',
                              description='Record rosbag flight logs while armed '
                                          '(flight_recorder, ~/drone_vision_logs)'),
        node('mavlink_listener', 'listener'),
        node('camera_node', 'camera'),
        node('drone_control', 'control'),
        node('flight_recorder', 'record'),
    ])
