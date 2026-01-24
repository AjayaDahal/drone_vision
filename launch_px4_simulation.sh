#!/bin/bash
# Launch PX4 SITL with iris_oak_d and custom world containing person model

cd ~/ws/px4-ws/PX4-Autopilot

echo "=========================================="
echo "  Launching PX4 SITL with iris_oak_d"
echo "=========================================="
echo "World: empty_with_person.world"
echo "Model: iris_oak_d (quadcopter + OAK-D camera)"
echo "Includes: keyboard-controllable person at (3,0,0)"
echo ""
echo "In Gazebo you should see:"
echo "  - Complete iris quadcopter (black/red body)"
echo "  - OAK-D camera (small black box on front)"
echo "  - Orange/tan cylinder person at (3, 0, 0)"
echo ""

# Launch with custom world via environment variable
export PX4_SITL_WORLD=empty_with_person
make px4_sitl gazebo-classic_iris_oak_d
