#!/usr/bin/env python3
"""
Launch file for Gazebo simulation with iris_oak_d drone

Starts all necessary nodes for vision-based follow-me system:
- gazebo_stream_node: Camera streaming to QGC
- blob_tracker_node: Direct orange color detection (simple & robust)
- mavlink_listener: QGC ROI interface
- offboard_control_node: PX4 offboard control (optional via launch arg)
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, LaunchConfigurationEquals

def launch_setup(context, *args, **kwargs):
    """Setup function to handle conditional node launching"""
    
    # Get launch configuration values
    controller_type = LaunchConfiguration('controller_type')
    controller_type_str = controller_type.perform(context)
    
    nodes_to_launch = []
    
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
    nodes_to_launch.append(gazebo_stream_node)

    # Blob tracker - Direct orange color detection (simple and robust)
    blob_tracker_node = Node(
        package='drone_vision',
        executable='tracker_node',
        name='blob_tracker_node',
        output='screen',
        remappings=[
            # Subscribes to /camera/preview from gazebo_stream_node
        ]
    )
    nodes_to_launch.append(blob_tracker_node)

    # MAVLink listener - receives ROI from QGC
    mavlink_listener = Node(
        package='drone_vision',
        executable='mavlink_listener',
        name='mavlink_listener',
        output='screen',
    )
    nodes_to_launch.append(mavlink_listener)

    # Offboard control node - only launch if controller_type is specified
    if controller_type_str in ['proportional', 'sqrt']:
        offboard_control_node = Node(
            package='drone_vision',
            executable='offboard_control_node',
            name='offboard_control_node',
            output='screen',
        )
        nodes_to_launch.append(offboard_control_node)
    # If controller_type is 'none', no controller is launched
    
    return nodes_to_launch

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
    
    controller_type_arg = DeclareLaunchArgument(
        'controller_type',
        default_value='none',
        description='Controller type: "proportional" or "sqrt" or "none" (manual)'
    )

    return LaunchDescription([
        qgc_ip_arg,
        qgc_port_arg,
        controller_type_arg,
        OpaqueFunction(function=launch_setup),
    ])
