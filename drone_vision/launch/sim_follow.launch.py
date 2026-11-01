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
Bench / SITL launch: drone_control + synthetic person (no OAK-D needed).

  # against the built-in kinematic stand-in (auto-engages OFFBOARD after 5 s):
  ros2 launch drone_vision sim_follow.launch.py fake_px4:=true
  # against PX4 SITL (it sends offboard MAVLink to udp 14540 by default):
  ros2 launch drone_vision sim_follow.launch.py
Then: ros2 service call /vision/enable_tracking std_srvs/srv/SetBool "{data: true}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    default_config = PathJoinSubstitution(
        [FindPackageShare('drone_vision'), 'config', 'drone_vision.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('fake_px4', default_value='false',
                              description='Run the kinematic fake_px4 instead of PX4 SITL'),
        DeclareLaunchArgument('pattern', default_value='line',
                              description='Synthetic person motion: static | line | circle'),
        ExecuteProcess(
            cmd=['ros2', 'run', 'drone_vision', 'fake_px4', '--auto-offboard', '5'],
            output='screen', condition=IfCondition(LaunchConfiguration('fake_px4'))),
        Node(package='drone_vision', executable='drone_control', name='drone_control',
             output='screen', parameters=[config, {'mavlink_url': 'udpin:127.0.0.1:14540'}]),
        Node(package='drone_vision', executable='sim_person_node', name='sim_person',
             output='screen', parameters=[{'pattern': LaunchConfiguration('pattern')}]),
    ])
