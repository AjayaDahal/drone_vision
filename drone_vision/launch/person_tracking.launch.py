#!/usr/bin/env python3
"""
Person Tracking Launch File
Launches OAK-D camera node with person detection and MAVLink ROI listener.
Streams 1920x1080 video to UDP:5600 with blue overlay when tracking.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # MAVLink listener - receives ROI from QGC
        Node(
            package='drone_vision',
            executable='mavlink_listener',
            name='mavlink_listener',
            output='screen',
            parameters=[{
                'use_sim_time': False
            }]
        ),
        # Camera node - OAK-D person tracking with overlay
        Node(
            package='drone_vision',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[{
                'use_sim_time': False
            }]
        ),
    ])
