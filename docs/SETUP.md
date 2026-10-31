# Setup — companion computer, PX4 and QGC

## 1. Link architecture (replaces the old QGC-forwarding link)

```
 Flight controller TELEM2 ──UART 921600── Raspberry Pi: mavlink-router ──┬─ udp 14540 → drone_control
                                                                         ├─ udp 14560 → mavlink_listener
                                                                         └─ udp 14550 → QGC laptop (Wi-Fi)
 camera_node ── H.264/RTP udp 5600 ──────────────────────────────────────→ QGC video
```

`drone_control` must talk to PX4 directly (through mavlink-router), **not** through QGC's
"MAVLink forwarding": QGC forwarding is one-way (vehicle → forward target), so commands sent
back through it never reach PX4.

### Wiring and PX4 serial setup
* Pi GPIO14 (TX) → TELEM2 RX, GPIO15 (RX) → TELEM2 TX, GND → GND. Do not connect 5 V.
* Enable the Pi UART (`raspi-config` → Interface → Serial: login shell **no**, hardware **yes**).
* PX4 parameters: `MAV_1_CONFIG` = TELEM 2, `MAV_1_MODE` = Onboard, `SER_TEL2_BAUD` = 921600.

### mavlink-router
Build/install it from https://github.com/mavlink-router/mavlink-router, then:
```bash
sudo mkdir -p /etc/mavlink-router
sudo cp drone_vision/config/mavlink-router.conf /etc/mavlink-router/main.conf   # edit the QGC IP
sudo systemctl enable --now mavlink-router
```

## 2. PX4 safety parameters (set these before any flight)

| Parameter | Suggested | Why |
|---|---|---|
| `GF_ACTION` | Hold mode (or Land mode) | PX4-side geofence action |
| `GF_MAX_HOR_DIST` | 30 m | hard horizontal fence (node's soft fence acts first) |
| `GF_MAX_VER_DIST` | 3.5 m | hard ceiling slightly above the node's 3.05 m band |
| `RTL_RETURN_ALT` | ≤ `GF_MAX_VER_DIST` (or use Land actions) | default 60 m RTL climb would breach the fence |
| `COM_OF_LOSS_T` | 1.0 s | offboard-loss detection time |
| `COM_OBL_RC_ACT` | Hold mode or Position mode | what PX4 does if drone_control/Pi/link dies |
| `BAT_LOW_THR` / `BAT_CRIT_THR` / `COM_LOW_BAT_ACT` | keep `BAT_CRIT_THR` below the node's 20 % | battery failsafe owned by PX4 |
| RC | kill switch + mode switch with Position and Offboard | pilot takeover |

## 3. Software on the Pi

```bash
sudo apt install python3-pip
cd ~/drone_ws
rosdep install --from-paths src/drone_vision --ignore-src -y   # ROS, OpenCV, GStreamer
pip3 install --user -r src/drone_vision/drone_vision/requirements.txt   # depthai 3.x, pymavlink
colcon build --packages-select drone_vision_interfaces drone_vision
source install/setup.bash
```

* Use the **system** Python (`/usr/bin/python3`). Do not activate `~/drone_ws/.venv`: it has
  NumPy 2 and no OpenCV/PyGObject, so `camera_node` cannot run in it.
* Do not mix `--symlink-install` and normal builds in one workspace; if you switch, delete
  `build/` and `install/` first.
* `src/depthai-ros` is not used by drone_vision (it uses the DepthAI 3 Python API) and
  `ros-humble-depthai-ros` is installed from apt; the checkout carries `COLCON_IGNORE`.
* The YOLOv6-nano model is cached in `~/.depthai_cached_models` (parameter
  `model_cache_dir`). Run `camera_node` once with internet before a field day; offline it uses
  the cache. `~/drone_ws/models/*.blob` are not used.

## 4. Camera mount

Measure the OAK-D's downward tilt and set `camera_pitch_deg` in `config/drone_vision.yaml`
(0 = level). It is used to compute the true horizontal distance to the person. With a level
camera keep `target_altitude_m` below head height (default 1.5 m) — see
[SAFETY.md](SAFETY.md) §5.

## 5. QGC

* Video: Application Settings → Video → UDP h.264, port 5600.
* Vehicle link: QGC auto-connects to mavlink-router's UDP 14550 endpoint.
* Target selection: the custom QGC build sends `DEBUG_FLOAT_ARRAY` named `TARGET` with
  `[x, y, w, h]` normalized to the video (top-left origin); mavlink-router delivers it to
  `mavlink_listener` on UDP 14560.
