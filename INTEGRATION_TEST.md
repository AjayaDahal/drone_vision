# Integration Testing Guide

This guide provides step-by-step instructions for comprehensive testing of the Gazebo simulation system.

## Prerequisites

Run the validation script first:
```bash
cd ~/ws/drone_vision
./test_system.sh
```

All checks should pass before proceeding.

## Test 1: Basic Gazebo Launch

**Goal:** Verify PX4 SITL and Gazebo launch correctly with iris_oak_d model.

### Steps:
```bash
# Terminal 1: Launch PX4 SITL
cd ~/ws/px4-ws/PX4-Autopilot
make px4_sitl gazebo-classic_iris_oak_d
```

### Expected Results:
- Gazebo Classic opens with iris_oak_d drone
- Drone spawns at origin (0, 0, 0)
- walking_person model visible at (3, 0, 0)
- PX4 console shows "ekf2 [0]: starting GPS fusion"
- No red errors in console

### Verification:
```bash
# Terminal 2: Check ROS2 topics
ros2 topic list | grep oak_d

# Should see:
# /oak_d/depth/camera_info
# /oak_d/depth/image_raw
# /oak_d/depth/points
# /oak_d/rgb/camera_info
# /oak_d/rgb/image_raw
```

### Troubleshooting:
- **Model not spawning:** Check `$GAZEBO_MODEL_PATH` includes PX4 models
- **No camera topics:** Verify ROS2 is sourced, check Gazebo console for plugin errors
- **Crash on launch:** Try `make clean` then rebuild

---

## Test 2: Camera Stream Verification

**Goal:** Verify gazebo_stream_node processes camera topics correctly.

### Steps:
```bash
# Terminal 1: Keep PX4 SITL running from Test 1

# Terminal 2: Launch stream node only
cd ~/ws/drone_vision
source install/setup.bash
ros2 run drone_vision gazebo_stream_node
```

### Expected Results:
```
[gazebo_stream_node]: Gazebo Stream Node Started!
[gazebo_stream_node]: ✅ Streaming to 192.168.1.184:5600 at 1920x1080
```

### Verification:
```bash
# Terminal 3: Check republished topics
ros2 topic list | grep camera

# Should see:
# /camera/preview
# /camera/depth/image_rect_raw

# Check message rates
ros2 topic hz /camera/preview
# Expected: ~30 Hz

ros2 topic hz /camera/depth/image_rect_raw  
# Expected: ~30 Hz
```

### Troubleshooting:
- **No output:** Verify Gazebo is publishing `/oak_d/rgb/image_raw`
- **Low rate:** Check if Gazebo is paused (spacebar toggles)
- **GStreamer errors:** Install missing plugins: `sudo apt install gstreamer1.0-x264`

---

## Test 3: Depth Synchronization

**Goal:** Verify RGB and Depth frames are properly synchronized.

### Steps:
```bash
# Terminal 1: Keep PX4 SITL running
# Terminal 2: Keep gazebo_stream_node running

# Terminal 3: Run depth sync test
cd ~/ws/drone_vision
source install/setup.bash
python3 test/test_depth_sync.py
```

### Expected Results:
```
Statistics (after 10.0s):
  RGB frames received: 300 (30.0 Hz)
  Depth frames received: 300 (30.0 Hz)
  Synchronized frames: 290 (29.0 Hz)
  Sync success rate: 96.7%
  Latest timestamp diff: 2.34ms
✅ Synchronization working correctly!
```

### Verification:
- Sync rate should be > 95%
- Timestamp difference should be < 50ms
- Center depth value should be realistic (e.g., 2-10m depending on scene)

### Troubleshooting:
- **0% sync rate:** Check slop parameter (currently 0.1s = 100ms)
- **Low sync rate (<80%):** Increase `queue_size` in message_filters
- **NaN depth values:** Check Gazebo depth sensor configuration

---

## Test 4: MAVLink Connection

**Goal:** Verify mavlink_listener connects to PX4 SITL.

### Steps:
```bash
# Terminal 1: Keep PX4 SITL running

# Terminal 2: Launch mavlink listener
cd ~/ws/drone_vision
source install/setup.bash
ros2 run drone_vision mavlink_listener
```

### Expected Results:
```
[mavlink_debug_node]: Connecting to MAVLink: udpin:0.0.0.0:14550
[mavlink_debug_node]: ✅ Camera initialized for debug snapshots.
[mavlink_debug_node]: Waiting for ROI packets...
```

### Verification:
```bash
# Terminal 3: Send test MAVLink message (using mavproxy)
mavproxy.py --master=udp:127.0.0.1:14550

# In MAVProxy console:
# This simulates QGC sending ROI data
# (Real test requires QGC with TrackingManager)
```

### Troubleshooting:
- **Connection timeout:** Verify PX4 is on port 14550: `netstat -an | grep 14550`
- **No heartbeat:** Check PX4 console for MAVLink status

---

## Test 5: Full System Launch

**Goal:** Launch all nodes together using launch file.

### Steps:
```bash
# Terminal 1: Keep PX4 SITL running

# Terminal 2: Launch full vision system
cd ~/ws/drone_vision
source install/setup.bash
ros2 launch drone_vision gazebo_simulation.launch.py qgc_ip:=127.0.0.1
```

### Expected Results:
All 4 nodes should start:
```
[gazebo_stream_node]: Streaming to 127.0.0.1:5600
[tracker_node]: Tracker Node Started - Waiting for synced RGB+Depth frames
[mavlink_debug_node]: Waiting for ROI packets...
[offboard_control_node]: 🎮 Offboard Control Ready
```

### Verification:
```bash
# Terminal 3: Check all nodes running
ros2 node list

# Should see:
# /gazebo_stream_node
# /tracker_node
# /mavlink_debug_node
# /offboard_control_node
```

### Troubleshooting:
- **Node crash:** Check logs, verify all dependencies installed
- **Topic not found:** Ensure gazebo_stream_node started before tracker_node

---

## Test 6: Keyboard Person Control

**Goal:** Verify walking_person model responds to keyboard commands.

### Steps:
```bash
# Terminal 1: Keep PX4 SITL running
# Terminal 2: Keep vision system running

# Terminal 3: Launch keyboard control
cd ~/ws/drone_vision
source install/setup.bash
ros2 run drone_vision keyboard_teleop_node
```

### Controls:
- `W` - Move forward
- `S` - Move backward
- `A` - Turn left
- `D` - Turn right
- `SPACE` - Stop
- `Q` - Quit

### Expected Results:
- Person model moves in Gazebo when keys pressed
- Movement is smooth and responsive
- Can see person in drone's camera view

### Verification:
```bash
# Terminal 4: Monitor velocity commands
ros2 topic echo /person/cmd_vel

# Press W, should see:
# linear:
#   x: 1.0
# angular:
#   z: 0.0
```

---

## Test 7: QGroundControl Integration

**Goal:** Complete end-to-end test with QGC ROI selection.

### Steps:

1. **Launch everything:**
   ```bash
   # Terminal 1: PX4 SITL
   cd ~/ws/px4-ws/PX4-Autopilot
   make px4_sitl gazebo-classic_iris_oak_d
   
   # Terminal 2: Vision system
   cd ~/ws/drone_vision
   source install/setup.bash
   ros2 launch drone_vision gazebo_simulation.launch.py qgc_ip:=127.0.0.1
   
   # Terminal 3: Person control (optional)
   ros2 run drone_vision keyboard_teleop_node
   ```

2. **Launch QGroundControl:**
   - Should auto-connect to PX4 on UDP 14550
   - Video stream should appear (1920x1080)
   - View should show drone's perspective

3. **Test ROI Selection:**
   - Click on the person in video feed
   - Watch Terminal 2 for tracker messages
   - Should see: "Received BBox: [x, y, w, h]"
   - Should see: "✅ TRACKING: Box=[...]"

4. **Test Tracking:**
   ```bash
   # Terminal 4: Monitor tracking
   ros2 topic echo /vision/tracking_error
   
   # Should see continuous updates:
   # x: 0.15  (horizontal error)
   # y: -0.05 (vertical error)
   # z: 3.2   (distance in meters)
   ```

5. **Test Offboard Control:**
   - In QGC: Arm the drone
   - Takeoff to ~2m altitude (manual or guided)
   - Click on person to select target
   - Switch to OFFBOARD mode: `commander mode offboard`
   - Drone should orient toward person
   - Move person with keyboard (Terminal 3)
   - Drone should follow

### Expected Results:
- Video stream shows Gazebo camera view
- ROI click → tracker initialization
- Tracking data published continuously
- Offboard mode → drone follows target
- Drone maintains ~2.5m distance

### Troubleshooting:
- **No video:** Check QGC IP setting, verify GStreamer pipeline
- **No tracking:** Verify bbox received: `ros2 topic echo /vision/tracking_bbox`
- **Drone doesn't follow:** Check offboard_control logs, verify OFFBOARD mode active
- **Tracking lost:** Ensure person stays in camera FOV

---

## Success Criteria

✅ All nodes start without errors  
✅ Camera topics publish at 30 Hz  
✅ Depth sync rate > 95%  
✅ MAVLink connection established  
✅ Video streams to QGC  
✅ ROI selection → tracking initialization  
✅ Tracking publishes continuous error data  
✅ Keyboard person control works  
✅ Drone follows person in OFFBOARD mode  

---

## Known Issues and Workarounds

1. **GStreamer latency:** 200-500ms delay is normal for software encoding
2. **Tracking drift:** KCF tracker may drift over time, re-select ROI if needed
3. **Depth at boundaries:** Gazebo depth may have artifacts at object edges
4. **Person visibility:** Adjust Gazebo camera view if person not visible

---

## Next Steps After Successful Test

1. Tune PID gains for smoother following
2. Add geofencing safety limits
3. Integrate YOLO for automatic person detection
4. Test with multiple moving persons
5. Add obstacle avoidance
6. Port to hardware (Raspberry Pi + OAK-D)

---

## Reporting Issues

If tests fail, provide:
- Which test failed
- Error messages from all terminals
- Output of `ros2 topic list`
- Gazebo console errors
- Screenshots if visual issue

Good luck with testing! 🚁
