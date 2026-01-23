#!/bin/bash
# Quick Start Script for Gazebo Simulation with iris_oak_d
# Run this script to launch the complete simulation system

set -e

echo "=========================================="
echo "  PX4 Drone Vision Simulation - Quick Start"
echo "=========================================="
echo ""

# Colors
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Check if we're in the right directory
if [ ! -f "SIMULATION_README.md" ]; then
    echo "Error: Please run this script from ~/ws/drone_vision/"
    exit 1
fi

echo -e "${YELLOW}Step 1: Building drone_vision package...${NC}"
cd ~/ws/drone_vision
colcon build --symlink-install
source install/setup.bash
echo -e "${GREEN}✓ Build complete${NC}"
echo ""

echo -e "${YELLOW}Step 2: Instructions for launching PX4 SITL${NC}"
echo "Open a NEW terminal and run:"
echo "  cd ~/ws/px4-ws/PX4-Autopilot"
echo "  make px4_sitl gazebo-classic_iris_oak_d"
echo ""
echo "Wait for Gazebo to fully load and the iris_oak_d drone to spawn."
echo "You should see camera topics published."
echo ""
read -p "Press ENTER once PX4 SITL and Gazebo are running..."

echo -e "${YELLOW}Step 3: Verifying camera topics...${NC}"
if ros2 topic list | grep -q "/oak_d/rgb/image_raw"; then
    echo -e "${GREEN}✓ Camera topics detected${NC}"
else
    echo "Warning: Camera topics not found. Make sure Gazebo is running."
fi
echo ""

echo -e "${YELLOW}Step 4: Getting your IP address for QGC streaming...${NC}"
HOST_IP=$(hostname -I | awk '{print $1}')
echo "Detected IP: $HOST_IP"
read -p "Enter QGroundControl IP address [$HOST_IP]: " QGC_IP
QGC_IP=${QGC_IP:-$HOST_IP}
echo ""

echo -e "${YELLOW}Step 5: Launching vision system...${NC}"
echo "Starting: gazebo_stream_node, tracker_node, mavlink_listener, offboard_control_node"
echo ""

# Launch in background so we can continue
ros2 launch drone_vision gazebo_simulation.launch.py qgc_ip:=$QGC_IP &
LAUNCH_PID=$!

sleep 3
echo -e "${GREEN}✓ Vision system launched (PID: $LAUNCH_PID)${NC}"
echo ""

echo "=========================================="
echo "  System Ready!"
echo "=========================================="
echo ""
echo "Next steps:"
echo ""
echo "1. Launch QGroundControl on $QGC_IP"
echo "   - Video stream should appear automatically"
echo "   - Verify connection to PX4 SITL"
echo ""
echo "2. (Optional) Control the person model:"
echo "   Open a new terminal and run:"
echo "     cd ~/ws/drone_vision"
echo "     source install/setup.bash"
echo "     ros2 run drone_vision keyboard_teleop_node"
echo "   Controls: W/A/S/D for movement, SPACE to stop"
echo ""
echo "3. Test tracking:"
echo "   - In QGC video feed, click on the person"
echo "   - Check tracking status:"
echo "     ros2 topic echo /vision/tracking_error"
echo ""
echo "4. Fly and follow:"
echo "   - Arm: commander arm"
echo "   - Takeoff to ~2m altitude"
echo "   - Switch to OFFBOARD: commander mode offboard"
echo "   - Drone will follow the selected person"
echo ""
echo "=========================================="
echo ""
echo "To stop everything:"
echo "  killall -9 px4 gz gzserver gzclient"
echo "  pkill -f 'ros2 launch'"
echo ""
echo "For detailed documentation, see SIMULATION_README.md"
echo ""

# Keep script running
wait $LAUNCH_PID
