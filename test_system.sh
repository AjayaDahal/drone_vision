#!/bin/bash
# System Validation Script for Gazebo Simulation
# Tests each component systematically

set -e

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

echo -e "${BLUE}=========================================="
echo "  Drone Vision Simulation - System Test"
echo -e "==========================================${NC}"
echo ""

# Test 1: Check if package is built
echo -e "${YELLOW}Test 1: Checking drone_vision package...${NC}"
if [ -f "$HOME/ws/drone_vision/install/setup.bash" ]; then
    echo -e "${GREEN}✓ Package built successfully${NC}"
    source $HOME/ws/drone_vision/install/setup.bash
else
    echo -e "${RED}✗ Package not built. Run: cd ~/ws/drone_vision && colcon build${NC}"
    exit 1
fi
echo ""

# Test 2: Verify PX4 iris_oak_d model exists
echo -e "${YELLOW}Test 2: Checking PX4 iris_oak_d model...${NC}"
MODEL_SDF="$HOME/ws/px4-ws/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_oak_d/iris_oak_d.sdf"
if [ -f "$MODEL_SDF" ]; then
    echo -e "${GREEN}✓ iris_oak_d model found${NC}"
else
    echo -e "${RED}✗ iris_oak_d model not found at $MODEL_SDF${NC}"
    exit 1
fi
echo ""

# Test 3: Verify walking_person model exists
echo -e "${YELLOW}Test 3: Checking walking_person model...${NC}"
PERSON_SDF="$HOME/ws/px4-ws/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/walking_person/walking_person.sdf"
if [ -f "$PERSON_SDF" ]; then
    echo -e "${GREEN}✓ walking_person model found${NC}"
else
    echo -e "${RED}✗ walking_person model not found${NC}"
    echo "  This is optional but recommended for testing."
fi
echo ""

# Test 4: Check ROS2 nodes are available
echo -e "${YELLOW}Test 4: Checking ROS2 node executables...${NC}"
NODES=("gazebo_stream_node" "tracker_node" "mavlink_listener" "offboard_control_node" "keyboard_teleop_node")
ALL_NODES_OK=true
for node in "${NODES[@]}"; do
    if ros2 pkg executables drone_vision | grep -q "$node"; then
        echo -e "${GREEN}  ✓ $node${NC}"
    else
        echo -e "${RED}  ✗ $node not found${NC}"
        ALL_NODES_OK=false
    fi
done

if [ "$ALL_NODES_OK" = true ]; then
    echo -e "${GREEN}✓ All nodes available${NC}"
else
    echo -e "${RED}✗ Some nodes missing. Rebuild the package.${NC}"
    exit 1
fi
echo ""

# Test 5: Check required dependencies
echo -e "${YELLOW}Test 5: Checking Python dependencies...${NC}"
python3 -c "import cv2; import gi; gi.require_version('Gst', '1.0'); from gi.repository import Gst" 2>/dev/null
if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ OpenCV and GStreamer available${NC}"
else
    echo -e "${RED}✗ Missing dependencies (opencv-python or gstreamer)${NC}"
    exit 1
fi
echo ""

# Test 6: Check GStreamer plugins
echo -e "${YELLOW}Test 6: Checking GStreamer plugins...${NC}"
if gst-inspect-1.0 x264enc >/dev/null 2>&1; then
    echo -e "${GREEN}✓ x264enc plugin available${NC}"
else
    echo -e "${RED}✗ x264enc plugin missing. Install: sudo apt install gstreamer1.0-x264${NC}"
    exit 1
fi
echo ""

# Test 7: Verify launch file
echo -e "${YELLOW}Test 7: Checking launch file...${NC}"
LAUNCH_FILE="$HOME/ws/drone_vision/install/drone_vision/share/drone_vision/launch/gazebo_simulation.launch.py"
if [ -f "$LAUNCH_FILE" ]; then
    echo -e "${GREEN}✓ Launch file installed${NC}"
else
    echo -e "${RED}✗ Launch file not found${NC}"
    exit 1
fi
echo ""

# Test 8: Check if PX4 can be built
echo -e "${YELLOW}Test 8: Verifying PX4 build system...${NC}"
cd $HOME/ws/px4-ws/PX4-Autopilot
if make list_config_targets 2>/dev/null | grep -q "px4_sitl"; then
    echo -e "${GREEN}✓ PX4 build system ready${NC}"
else
    echo -e "${RED}✗ PX4 build system issue${NC}"
    exit 1
fi
echo ""

# Summary
echo -e "${BLUE}=========================================="
echo "  System Validation Summary"
echo -e "==========================================${NC}"
echo ""
echo -e "${GREEN}✓ All basic checks passed!${NC}"
echo ""
echo "Next steps for full integration test:"
echo ""
echo "1. Launch PX4 SITL (in separate terminal):"
echo "   cd ~/ws/px4-ws/PX4-Autopilot"
echo "   make px4_sitl gazebo-classic_iris_oak_d"
echo ""
echo "2. Wait for Gazebo to load, then verify camera topics:"
echo "   ros2 topic list | grep oak_d"
echo "   # Should see: /oak_d/rgb/image_raw and /oak_d/depth/image_raw"
echo ""
echo "3. Launch vision system:"
echo "   cd ~/ws/drone_vision"
echo "   source install/setup.bash"
echo "   ros2 launch drone_vision gazebo_simulation.launch.py qgc_ip:=127.0.0.1"
echo ""
echo "4. Verify all nodes running:"
echo "   ros2 node list"
echo "   # Should see: gazebo_stream_node, tracker_node, mavlink_listener, offboard_control_node"
echo ""
echo "5. Test person control (optional):"
echo "   ros2 run drone_vision keyboard_teleop_node"
echo ""
echo "6. Launch QGroundControl and test ROI selection"
echo ""
echo -e "${BLUE}==========================================${NC}"
