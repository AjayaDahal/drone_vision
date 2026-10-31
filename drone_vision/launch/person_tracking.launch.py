"""
Hardware launch: QGC target listener + OAK-D camera + PX4 follow controller + flight log.

Nodes are respawned if they exit (e.g. the OAK-D drops off USB). drone_control never
resumes control after a restart: the pilot must re-engage OFFBOARD.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

LOG_DIR = os.path.expanduser('~/drone_vision_logs')
RECORDED_TOPICS = ['/drone_control/status', '/vision/person_tracking', '/vision/tracking_bbox',
                   '/vision/gcs_host', '/rosout']


def generate_launch_description():
    os.makedirs(LOG_DIR, exist_ok=True)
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
                              description=f'Record a flight log (rosbag) into {LOG_DIR}'),
        node('mavlink_listener', 'listener'),
        node('camera_node', 'camera'),
        node('drone_control', 'control'),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--max-bag-size', '100000000'] + RECORDED_TOPICS,
            cwd=LOG_DIR, output='log', condition=IfCondition(LaunchConfiguration('record'))),
    ])
