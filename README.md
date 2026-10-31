# drone_vision — OAK-D person following for PX4

An operator selects a person on the QGC video; an OAK-D on the drone detects and tracks that
person on-device (YOLOv6-nano + stereo depth + ObjectTracker), and a companion-computer
controller makes a PX4 multicopter follow at a fixed standoff inside a safety envelope.

> **Read [docs/SAFETY.md](docs/SAFETY.md) before flying.** This code has been tested in unit,
> closed-loop (MAVLink vehicle stand-in) and bench runs, **not in flight**.

## Packages

| Package | Type | Contents |
|---|---|---|
| `drone_vision_interfaces` | ament_cmake | `PersonTracking.msg`, `DroneControlStatus.msg` |
| `drone_vision` | ament_python | nodes, control law, MAVLink link, tests, launch, config |

| Executable | Role |
|---|---|
| `mavlink_listener` | QGC `DEBUG_FLOAT_ARRAY "TARGET"` → `/vision/tracking_bbox` |
| `camera_node` | OAK-D detection/tracking, locks onto the selected person's track ID, publishes `/vision/person_tracking`, streams annotated H.264 to QGC |
| `drone_control` | follow controller + safety state machine, talks MAVLink 2 to PX4; service `/vision/enable_tracking`, status on `/drone_control/status` |
| `sim_person_node` | synthetic camera: a scripted walking person, for SITL/bench tests |
| `fake_px4` | kinematic PX4 stand-in speaking MAVLink (bench tests without a drone) |

Code layout inside `drone_vision/drone_vision/`: `control_law.py` (pure math — every sign
convention is unit tested), `px4_link.py` (MAVLink: single reader, autopilot-only state,
PX4 mode encoding), `target_selection.py` (ROI → track-ID lock), `overlay.py`, plus the nodes.

## Quick start

```bash
cd ~/drone_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select drone_vision_interfaces drone_vision && source install/setup.bash

# bench test, no drone or camera: fake PX4 + synthetic person
ros2 launch drone_vision sim_follow.launch.py fake_px4:=true
ros2 service call /vision/enable_tracking std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /drone_control/status

# on the drone (after docs/SETUP.md)
ros2 launch drone_vision person_tracking.launch.py
```

With PX4 SITL instead of `fake_px4`: start e.g. `make px4_sitl gz_x500`, then
`ros2 launch drone_vision sim_follow.launch.py`, take off in Position mode, enable tracking and
switch to Offboard.

## Tests

```bash
colcon test --packages-select drone_vision_interfaces drone_vision && colcon test-result --verbose
```

`test_control_law.py` (frame conventions, envelope, geofence, feed-forward),
`test_px4_link.py` (real MAVLink encode/decode, heartbeat filtering, mode encoding),
`test_closed_loop.py` (the real node vs `fake_px4` over UDP: following, back-off, target loss,
pilot takeover, RTL race, link loss, pre-checks), `test_target_selection.py`,
`test_mavlink_listener.py`, `test_overlay.py`, plus flake8/pep257.

## Configuration

All parameters live in [`drone_vision/config/drone_vision.yaml`](drone_vision/config/drone_vision.yaml)
(GCS IP, ports, model, follow distances, altitude band, geofence, failsafe mode, ...).
Hardware link and PX4 parameters: [docs/SETUP.md](docs/SETUP.md).

## History

This branch (`yolov6n-person-detection`) is the consolidated line of development.
Earlier experiments are kept for reference only:
`oakd-camera` (host-side tracker), `offboard-control` and `gazebo_simulation_iris`
(Gazebo/blob-tracker prototype), `ids-ueye-camera` (IDS camera), and the separate
`px4-followme-ros2` repository (uXRCE-DDS/YOLOv8 prototype). The original safety write-up is
preserved as [docs/SAFETY_FEATURES_original.md](docs/SAFETY_FEATURES_original.md); it did not
match the code and is superseded by [docs/SAFETY.md](docs/SAFETY.md).
