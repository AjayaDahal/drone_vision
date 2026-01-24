#!/usr/bin/env python3
"""
Launch file for Gazebo simulation with iris_oak_d drone

Starts all necessary nodes for vision-based follow-me system:
- gazebo_stream_node: Camera streaming to QGC
- tracker_node: Visual tracking
- mavlink_listener: QGC ROI interface
- offboard_control_node: PX4 offboard control
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Launch arguments
    qgc_ip_arg = DeclareLaunchArgument(
        'qgc_ip',
        default_value='192.168.1.184',
        description='QGroundControl IP address for video streaming'
    )
    
    qgc_port_arg = DeclareLaunchArgument(
        'qgc_port',
        default_value='5600',
        description='QGroundControl UDP port for video streaming'
    )

    # Gazebo stream node - handles camera topics and QGC streaming
    gazebo_stream_node = Node(
        package='drone_vision',
        executable='gazebo_stream_node',
        name='gazebo_stream_node',
        output='screen',
        parameters=[{
            'pc_ip': LaunchConfiguration('qgc_ip'),
            'udp_port': LaunchConfiguration('qgc_port'),
        }],
        remappings=[
            # Gazebo topics -> Standard camera topics for tracker
            ('/oak_d/rgb/image_raw', '/oak_d/rgb/image_raw'),
            ('/oak_d/depth/image_raw', '/oak_d/depth/image_raw'),
        ]
    )

    # Tracker node - OpenCV tracking with depth estimation
    tracker_node = Node(
        package='drone_vision',
        executable='tracker_node',
        name='tracker_node',
        output='screen',
        remappings=[
            # Already subscribes to /camera/preview and /camera/depth/image_rect_raw
            # which are published by gazebo_stream_node
        ]
    )

    # MAVLink listener - receives ROI from QGC
    mavlink_listener = Node(
        package='drone_vision',
        executable='mavlink_listener',
        name='mavlink_listener',
        output='screen',
    )

    # Offboard control node - PID control for following
    offboard_control_node = Node(
        package='drone_vision',
        executable='offboard_control_node',
        name='offboard_control_node',
        output='screen',
    )

    return LaunchDescription([
        qgc_ip_arg,
        qgc_port_arg,
        gazebo_stream_node,
        tracker_node,
        mavlink_listener,
        offboard_control_node,
    ])
