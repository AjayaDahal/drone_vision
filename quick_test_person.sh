#!/bin/bash

echo "================================================"
echo "  Quick Test for Person Movement"
echo "================================================"
echo ""
echo "Make sure you have:"
echo "  1. PX4 SITL running (./launch_px4_simulation.sh)"
echo "  2. ROS nodes running (ros2 launch drone_vision gazebo_simulation.launch.py)"
echo ""
echo "This will publish forward movement for 3 seconds..."
echo ""

source ~/ws/drone_vision/install/setup.bash

ros2 topic pub --once /person/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.0}}" &
sleep 1
ros2 topic pub --once /person/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.0}}" &
sleep 1  
ros2 topic pub --once /person/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.0}}" &
sleep 1
ros2 topic pub --once /person/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"

echo ""
echo "Done! Did the person move in Gazebo?"
