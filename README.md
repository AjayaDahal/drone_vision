# Drone Vision - PX4 Follow-Me System

Vision-based autonomous person following for PX4 drones using OpenCV tracking and offboard control.

## 🌟 Features

- **Visual Tracking**: OpenCV KCF tracker with depth estimation
- **Offboard Control**: PID-based velocity control for smooth following
- **QGC Integration**: ROI selection via QGroundControl video feed
- **Hardware Support**: OAK-D depth camera (DepthAI API)
- **Simulation Support**: Gazebo Classic with iris_oak_d model

## 📂 Branch Structure

| Branch | Purpose | Status |
|--------|---------|--------|
| `master` | Initial OAK-D camera node | ✅ |
| `oakd-camera` | MAVLink tracking with depth | ✅ |
| `offboard-control` | **Hardware**: OAK-D + PX4 offboard | ✅ Ready |
| `gazebo_simulation_iris` | **Simulation**: Gazebo Classic SITL | ✅ **Ready for Testing** |

## 🚀 Quick Start

### For Gazebo Simulation

```bash
# 1. Build the package
cd ~/ws/drone_vision
git checkout gazebo_simulation_iris
colcon build --symlink-install
source install/setup.bash

# 2. Run system validation
./test_system.sh

# 3. Launch PX4 SITL (Terminal 1)
cd ~/ws/px4-ws/PX4-Autopilot
make px4_sitl gazebo-classic_iris_oak_d

# 4. Launch vision system (Terminal 2)
cd ~/ws/drone_vision
source install/setup.bash
ros2 launch drone_vision gazebo_simulation.launch.py qgc_ip:=127.0.0.1

# 5. Control test person (Terminal 3, optional)
ros2 run drone_vision keyboard_teleop_node

# 6. Launch QGroundControl and test!
```

**See [SIMULATION_README.md](SIMULATION_README.md) for detailed setup**  
**See [INTEGRATION_TEST.md](INTEGRATION_TEST.md) for testing procedures**

### For Hardware Deployment

```bash
cd ~/ws/drone_vision
git checkout offboard-control
# Follow hardware-specific setup in that branch
```

## 📋 System Architecture

```
┌─────────────────────────────────────────────────────────┐
│  Camera Source (OAK-D Hardware OR Gazebo Simulation)   │
│  • RGB: 1280x800 @ 30Hz                                 │
│  • Depth: 640x400 @ 30Hz                                │
└────────────────────┬────────────────────────────────────┘
                     │
                     ▼
┌─────────────────────────────────────────────────────────┐
│  Stream Node (hardware: stream_node.py)                 │
│               (simulation: gazebo_stream_node.py)       │
│  • Preview generation (300x300 for tracking)            │
│  • H264 encoding & UDP streaming to QGC (1920x1080)    │
│  • Depth republishing                                   │
└────────────────────┬────────────────────────────────────┘
                     │
        ┌────────────┴───────────┐
        ▼                        ▼
┌──────────────┐        ┌──────────────────┐
│ QGroundControl│       │  tracker_node    │
│ • Video view  │       │ • OpenCV KCF     │
│ • ROI select  │◄──────┤ • Depth fusion   │
└───────┬───────┘       └────────┬─────────┘
        │                        │
        │ MAVLink                │ /vision/tracking_error
        │ DEBUG_FLOAT_ARRAY      │ (x, y, distance)
        ▼                        ▼
┌──────────────────┐    ┌──────────────────┐
│ mavlink_listener │───▶│ offboard_control │
│ • Port 14550     │    │ • PID control    │
└──────────────────┘    └────────┬─────────┘
                                 │
                                 │ MAVLink velocity commands
                                 ▼
                        ┌──────────────────┐
                        │   PX4 Autopilot  │
                        │ • OFFBOARD mode  │
                        └──────────────────┘
```

## 🛠️ Components

### Core Nodes

| Node | Purpose | Branch |
|------|---------|--------|
| `stream_node.py` | OAK-D hardware camera pipeline | offboard-control |
| `gazebo_stream_node.py` | Gazebo camera interface | gazebo_simulation_iris |
| `tracker_node.py` | Visual tracking with depth | Both |
| `mavlink_listener.py` | QGC ROI interface | Both |
| `offboard_control_node.py` | PID-based following | Both |
| `keyboard_teleop_node.py` | Person control for testing | gazebo_simulation_iris |

### Test Tools

- `test_system.sh` - Pre-flight validation (gazebo_simulation_iris)
- `test_depth_sync.py` - Depth synchronization checker (gazebo_simulation_iris)
- `quick_start.sh` - Automated launch helper (gazebo_simulation_iris)

## 📖 Documentation

| Document | Description |
|----------|-------------|
| [SIMULATION_README.md](SIMULATION_README.md) | Complete Gazebo setup guide |
| [INTEGRATION_TEST.md](INTEGRATION_TEST.md) | Step-by-step testing procedures |
| [COMPLETION_SUMMARY.md](COMPLETION_SUMMARY.md) | Implementation status & deliverables |

## 🎯 Control Parameters

Located in `offboard_control_node.py`:

```python
Kp_dist = 0.5   # Distance control gain
Kp_alt = 0.8    # Altitude control gain  
Kp_yaw = 1.2    # Yaw rate control gain
target_distance = 2.5  # Following distance (meters)
max_velocity = 1.0     # Speed limit (m/s)
```

## 🧪 Testing Status

| Test | Status |
|------|--------|
| Package build | ✅ |
| Gazebo models | ✅ |
| ROS2 nodes | ✅ |
| Dependencies | ✅ |
| Launch files | ✅ |
| Documentation | ✅ |
| **Live Integration** | ⏳ Pending |

## 🔧 Requirements

### Hardware Branch
- Luxonis OAK-D camera
- PX4-compatible flight controller
- Companion computer (Raspberry Pi 4+)
- ROS 2 Humble/Foxy

### Simulation Branch
- PX4-Autopilot with iris_oak_d model
- Gazebo Classic 11.x
- ROS 2 Humble/Foxy
- QGroundControl
- GStreamer with x264 plugin

## 📦 Installation

```bash
# ROS 2 dependencies
sudo apt install ros-humble-cv-bridge ros-humble-image-transport

# GStreamer (simulation only)
sudo apt install gstreamer1.0-plugins-base gstreamer1.0-x264

# Python packages
pip3 install pymavlink opencv-python

# For hardware: depthai library
pip3 install depthai
```

## 🤝 Contributing

This project is part of the PX4 ecosystem. Contributions welcome!

1. Fork the repository
2. Create feature branch
3. Test thoroughly (use INTEGRATION_TEST.md)
4. Submit pull request

## 📄 License

BSD 3-Clause (follows PX4 licensing)

## 🐛 Known Issues

1. **Simulation**: Software H264 encoding adds 200-500ms latency
2. **Tracking**: KCF tracker may drift over long periods - re-select ROI as needed
3. **Depth**: Gazebo depth has artifacts at object boundaries

## 🔮 Future Work

- [ ] YOLO-based automatic person detection
- [ ] Multi-person tracking
- [ ] Obstacle avoidance using depth data
- [ ] Geofencing safety limits
- [ ] Hardware-accelerated H264 encoding
- [ ] Integration with PX4 collision prevention

## 📞 Support

For issues specific to:
- **Hardware setup**: Check `offboard-control` branch
- **Simulation**: See [SIMULATION_README.md](SIMULATION_README.md)
- **Testing**: Follow [INTEGRATION_TEST.md](INTEGRATION_TEST.md)

## 🎓 Acknowledgments

- PX4 Development Team
- Luxonis (OAK-D)
- QGroundControl Project
- ROS 2 Community

---

**Status**: ✅ Simulation branch complete and ready for testing!  
**Last Updated**: January 22, 2026
