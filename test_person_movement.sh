#!/bin/bash

echo "============================================"
echo "  Testing Person Movement in Gazebo"
echo "============================================"
echo ""
echo "This script will:"
echo "  1. Check if person model is spawned"
echo "  2. Check if velocity controller is running"
echo "  3. Send test movement commands"
echo ""

# Source ROS
source ~/ws/drone_vision/install/setup.bash

echo "1. Checking if person model exists in Gazebo..."
gz model -m target_person -i 2>/dev/null | head -5 || echo "Model check via gz command"

echo ""
echo "2. Checking if velocity controller is running..."
ros2 node list | grep velocity_controller

echo ""
echo "3. Publishing test movement command (forward for 2 seconds)..."
echo "   Watch the person in Gazebo - it should move forward!"
timeout 2 ros2 topic pub /person/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

echo ""
echo "Test complete! Check Gazebo to see if person moved forward."
echo "If person moved, try running keyboard control with:"
echo "  ros2 run drone_vision keyboard_teleop_node"
