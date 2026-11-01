# Setup — companion computer, PX4 and QGC

Short version (once per Pi):

```bash
cd ~/drone_ws/src/drone_vision
deploy/setup_companion.sh --dry-run      # preview
sudo deploy/setup_companion.sh           # apply (idempotent, keeps backups), then reboot
ros2 run drone_vision preflight_check    # must show 0 FAIL before every field session
```

Without sudo, `deploy/setup_companion.sh` does only the per-user parts (stack starts at boot,
shell settings, pinned model) and lists every step that still needs root.

| Step | Needs root | What it does |
|---|---|---|
| 1 | yes | serial console and login prompt off the PX4 UART, PL011 UART on GPIO14/15 (`disable-bt`) |
| 2 | yes | Wi-Fi power saving off |
| 3 | yes | mavlink-router: builds it as your user if needed, installs it, config + restart drop-in |
| 4 | no | the stack as a systemd **user** service with lingering (starts at boot) |
| 5 | yes | OAK-D udev rule |
| 6–7 | no | pinned detector model; `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=42` in `~/.bashrc` |

## 1. Link architecture

```
 Flight controller ─USB (or TELEM2 UART 921600)─ Raspberry Pi: mavlink-router ─┬─ udp 14540 → drone_control
                                                                                ├─ udp 14560 → mavlink_listener
                                                                                └─ udp 14550 ← QGC connects (Wi-Fi)
 QGC ── heartbeat (2nd target host of its UDP link) ─────────────────────────── udp 14560 → mavlink_listener
 QGC fork ── ROI packet DEBUG_FLOAT_ARRAY "TARGET" to roiUdpTargetIP ────────── udp 14560 → mavlink_listener
 camera_node ── H.264/RTP udp 5600 ──→ the IP QGC's packets come from (learned automatically)
```

* `drone_control` must talk to PX4 directly (through mavlink-router), **not** through QGC's
  "MAVLink forwarding", which is one-way (vehicle → forward target). It listens on
  **127.0.0.1**:14540 only: a MAVLink UDP server sends to every address it ever heard from,
  so a Wi-Fi-facing port would let any device join (and spoof) the PX4 link.
* No laptop IP is configured on the Pi: QGC connects *to* the Pi, and the video follows the
  address QGC's packets to UDP 14560 come from (`gcs_host: auto`). Until QGC has been heard
  there, video goes to `gcs_host_fallback` — hence the second target host in §5.
* Verified on the bench with the real mavlink-router v4 and this configuration (PX4 stand-in
  on an emulated serial port): QGC on the Server endpoint gets PX4 and drone_control traffic
  incl. `DV:` messages, and a TARGET sent over QGC's vehicle link reaches mavlink_listener.

### Flight-controller link: USB or TELEM2
`setup_companion.sh` points mavlink-router at a flight controller plugged into the Pi's USB if
there is one, otherwise at the GPIO UART; force either with `--fc-device /dev/serial0` (or a
`/dev/serial/by-id/…` path). `preflight_check` shows which one is used and FAILs if it is gone.

| | USB (this drone: NXP FMUK66, PX4 1.13.0) | TELEM2 → GPIO UART (PX4's recommendation) |
|---|---|---|
| Wiring | USB cable FC ↔ Pi; secure the connector (strain relief) | JST-GH ↔ GPIO14/15 + GND (below) |
| PX4 | nothing to configure; PX4 refuses to arm with USB connected unless `CBRK_USB_CHK` = 197848 (already set on this FC) | `MAV_1_CONFIG` = TELEM 2, `MAV_1_MODE` = Onboard, `SER_TEL2_BAUD` = 921600 (this FC: `MAV_1_CONFIG` = 0) |
| Power | without a flight battery the FC and its GPS run on the Pi's USB power, shared with the OAK-D (§4) | independent |

Verified on the bench (2026-10-31) over USB: drone_control locked onto PX4, received home,
reported `DISARMED` / `HOLD` and verified the PX4 safety parameters.

### Serial wiring (TELEM2 only; why the setup script matters)
* Pi GPIO14 (TX) → TELEM2 RX, GPIO15 (RX) → TELEM2 TX, GND → GND. Do not connect 5 V.
* Out of the box this Pi's GPIO14/15 carry the **Linux console and a login prompt**, on the
  **mini-UART** (small FIFOs, no parity or framing-error detection: it loses bytes at
  MAVLink's 921600 baud), while Bluetooth uses the good PL011 UART.
  PX4 would receive boot messages instead of MAVLink. `setup_companion.sh` removes
  `console=serial0` from `cmdline.txt`, adds `dtoverlay=disable-bt` to `config.txt` and
  disables `serial-getty@ttyS0` / `hciuart`. After reboot `/dev/serial0 → ttyAMA0`.
* PX4: `MAV_1_CONFIG` = TELEM 2, `MAV_1_MODE` = Onboard, `SER_TEL2_BAUD` = 921600.

### mavlink-router
Not packaged for Ubuntu 22.04. `deploy/build_mavlink_router.sh` builds v4 as a normal user
into `~/mavlink-router` (meson and ninja from pip, ~5 min on a Pi 4); `sudo
setup_companion.sh` runs it if needed, installs the binary and its systemd unit, installs
`config/mavlink-router.conf` as `/etc/mavlink-router/main.conf`, and adds a drop-in that
restarts the router forever (it exits when its serial port errors; the stock unit gives up
after a few quick failures).

### Field network
Use a small travel router (or a phone hotspot) that both the Pi and the laptop join, or run a
hotspot on the Pi. **Give the Pi a fixed address** (DHCP reservation on the router): the
custom QGC needs it as a literal IP (§5). Wi-Fi power saving is turned off by the setup
script (a NetworkManager setting, or on Ubuntu Server images like this one `iw` plus a
networkd-dispatcher hook) — otherwise expect multi-second stalls. Use a **WPA2-protected**
network: MAVLink and the UDP selection port have no authentication, so anyone on an open
network could send target selections or pull the video to their own machine.

## 2. PX4 safety parameters (drone_control verifies these and refuses to follow otherwise)

| Parameter | Suggested | Checked by drone_control |
|---|---|---|
| `GF_ACTION` | Hold mode (or Land mode) | **blocks** if None/Warning; warns on Terminate |
| `GF_MAX_HOR_DIST` | 35 m (just outside the node's 30 m) | **blocks** if 0 |
| `GF_MAX_VER_DIST` | 3.5 m | **blocks** if 0 |
| `RTL_RETURN_ALT` | ≤ `GF_MAX_VER_DIST` | warns if above (RTL would breach the fence) |
| `COM_OF_LOSS_T` | 1.0 s | warns if > 2 s |
| `COM_OBL_RC_ACT` | Hold mode or Position mode | **blocks** if Terminate/Lockdown/Disarm (a Pi crash would drop the vehicle) or, on PX4 1.13, Disabled (-1: the vehicle would keep flying its last setpoint); warns on Manual/Stabilized |
| `COM_OBL_ACT` (PX4 ≤ 1.13, offboard loss without RC) | Land or Hold | **blocks** if Terminate/Lockdown/Disabled, when the autopilot has it |
| `BAT_CRIT_THR` | below the node's `battery_critical_percent` (20 %) | warns otherwise |
| `COM_LOW_BAT_ACT` | 3: Return at critical, land at emergency level | warns if 0 (Warning: PX4 never lands on an empty battery) |
| `COM_RCL_EXCEPT` | must **not** exempt Offboard | not checked |
| RC | kill switch + mode switch with Position and Offboard | — |

**This drone's FMUK66 (PX4 1.13.0), 2026-10-31.** As found, follow mode was blocked: both
fences 0 (PX4 geofence off), `RTL_RETURN_ALT` 30 m, `COM_LOW_BAT_ACT` 0. Set over MAVLink and
verified after an FC reboot: `GF_MAX_HOR_DIST` 0 → 35, `GF_MAX_VER_DIST` 0 → 3.5,
`RTL_RETURN_ALT` 30 → 3, `COM_LOW_BAT_ACT` 0 → 3. Already fine: `GF_ACTION` Hold,
`COM_OBL_RC_ACT` Position, `COM_OF_LOSS_T` 1 s, `BAT_CRIT_THR` 7 %, `COM_RCL_EXCEPT` 0, kill
switch (channel 8), Offboard switch (channel 7). All 903 parameters as found are saved in
`~/drone_vision_logs/px4_params_backup_20261031-201917.params` (QGC → Vehicle Setup →
Parameters → Tools → Load from file restores them); each change is logged in
`~/drone_vision_logs/px4_param_changes.log`. These limits apply to every flight of this
vehicle: restore the backup before flying missions above 3.5 m.

## 3. Software on the Pi

```bash
sudo apt install python3-pip
cd ~/drone_ws
rosdep install --from-paths src/drone_vision --ignore-src -y   # ROS, OpenCV, GStreamer
pip3 install --user -r src/drone_vision/drone_vision/requirements.txt   # depthai 3.x, pymavlink
colcon build --packages-select drone_vision_interfaces drone_vision
source install/setup.bash
```

* The stack runs as the systemd **user** service `drone-vision` (installed by the setup
  script; lingering makes it start at boot without a login) with `ROS_LOCALHOST_ONLY=1` and
  `ROS_DOMAIN_ID=42`; your shell gets the same via `.bashrc`. No sudo needed:

  ```bash
  systemctl --user status drone-vision       # running? (restarted automatically if it crashes)
  journalctl --user -u drone-vision -f       # live logs
  systemctl --user restart drone-vision      # after colcon build
  systemctl --user stop drone-vision         # before running nodes by hand (OAK-D opens once)
  systemctl --user disable --now drone-vision  # do not start at boot any more
  ```
* Logs, all under `~/drone_vision_logs`: `flight_<date>-<time>/` rosbags, recorded only
  while the vehicle is armed (the oldest are deleted beyond 2 GB), and `ros/` node log files
  (deleted after 14 days). Nothing in `~/.ros/log` is touched.
* Use the **system** Python. Do not activate `~/drone_ws/.venv` (NumPy 2, no OpenCV/PyGObject).
* Do not mix `--symlink-install` and normal builds; if you switch, delete `build/` and `install/`.
* `src/depthai-ros` is not used (it carries `COLCON_IGNORE`); `ros-humble-depthai-ros` is on apt.
* The detector is loaded from a **pinned archive**
  (`~/.local/share/drone_vision/models/YOLOv6_Nano-R2_COCO_512x288.rvc2.tar.xz`, copied by the
  setup script); only if that file is missing does the node fall back to the DepthAI zoo
  cache, with a warning in the log.

## 4. Camera

* **Power the OAK-D from its external 5 V supply** (a BEC on the drone). On the Pi's USB power
  alone it browns out as soon as its cameras start and reconnects every ~2 s (measured on
  this Pi with the FMUK66 also on USB power: 100 reconnects in 4 min, camera never published).
  `preflight_check --live` detects that loop and says so.
* Plug the OAK-D into a **blue USB3 port with a USB3 cable**. On USB2 the node falls back to a
  960x540@20 stream and shows a warning on the video (tracking still runs at ~20 Hz).
* Measure the downward tilt and set `camera_pitch_deg`; set `camera_upside_down: true` if the
  OAK-D is mounted rotated 180°. Verify on the bench: a person stepping to the drone's right
  must make `ros2 topic echo /vision/person_tracking` show `x_m` > 0 and move the box right.
* With a level camera keep `target_altitude_m` below head height (default 1.5 m).

## 5. QGC

Custom build: `AjayaDahal/qgroundcontrol`, branch `feature/roi-tracking`. On every laptop
that will fly (settings are per machine):

1. **Comm Links → Add → UDP**, auto-connect, target hosts **`<pi>:14550`** (mavlink-router)
   **and `<pi>:14560`** (mavlink_listener). `<pi>` = the Pi's fixed IP (`px4-wizard-pi.local`
   also works, but QGC resolves it once when the target is added and stores the IP). QGC
   sends its 1 Hz heartbeat to both; the one on 14560 tells the Pi where to send the video.
2. **General → ROI UDP target IP (`roiUdpTargetIP`) = the Pi's IP.** It defaults to
   `127.0.0.1` (for SITL), and this build parses it as a literal IP only (no hostnames). With
   a wrong value selections silently go nowhere.
3. **Video → UDP h.264, port 5600.**
4. Check: `ros2 run drone_vision preflight_check --live` must show `GCS PASS ground station
   heard at <laptop-ip>`, and a box drawn on the video must produce a `LOCKED` banner.

* The selection is one UDP packet with no acknowledgement: if no `SEARCHING`/`LOCKED` banner
  appears within a second, draw the box again.
* This build normalizes the box to the whole video widget, not to the picture inside it, so
  a window whose shape differs from 16:9 shifts the box (see [PREMORTEM.md](PREMORTEM.md) G3).
  Always check that the box the drone draws is on the right person before Offboard.
* Without the custom QGC: point the drone at the person and run
  `ros2 service call /vision/select_center_target std_srvs/srv/Trigger`.
* Messages prefixed `DV:` in QGC come from drone_control (enable/refusal reasons, failsafes,
  camera offline, Pi under-voltage, position jumps).
