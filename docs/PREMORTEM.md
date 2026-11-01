# Premortem — "drone_vision failed in the field"

*Method:* assume it is a few months from now and the first field days failed. Work backwards
through a field day (boot → link → camera → flight → operator → aftermath), check every
suspected cause against **this** hardware (Raspberry Pi 4 `px4-wizard-pi`, OAK-D, Ubuntu
22.04), the code, and the custom QGC fork (`AjayaDahal/qgroundcontrol`, branch
`feature/roi-tracking`), then fix what can be fixed in software and document the rest.

Likelihood/Severity: H = high, M = medium, L = low. **Status:** ✅ fixed in code/config and
tested · 🛠 fixed by `deploy/setup_companion.sh` (needs sudo, you run it once) · 📋 operational,
documented here and in [SETUP.md](SETUP.md) / [SAFETY.md](SAFETY.md).

## A. "Nothing worked when we got to the field"

| # | Failure story | L/S | Evidence on this Pi | Fix | Status |
|---|---|---|---|---|---|
| F1 | PX4 link never came up: the Pi's **Linux console and a login prompt are on the UART** wired to TELEM2, and GPIO14/15 are the **mini-UART** (small FIFOs, no parity/framing-error detection, no flow control: per the Raspberry Pi docs it loses characters at high baud rates such as MAVLink's 921600); Bluetooth owns the PL011 | H/H | `/proc/cmdline` has `console=ttyS0,115200`, `serial-getty@ttyS0` active, `/dev/serial0 → ttyS0`, `hciuart` active | setup script removes the console, adds `dtoverlay=disable-bt`, disables getty/hciuart; `preflight_check` FAILs until done. **Applied 2026-10-31, verified after reboot:** no serial console, `/dev/serial0 → ttyAMA0`, getty/hciuart masked | ✅ |
| F2 | Stack had to be started over SSH; after a battery swap / reboot nothing ran | H/H | started manually so far | `drone-vision` systemd **user** service (lingering: starts at boot, installed without root) + mavlink-router system service; verified: SIGKILL of the stack → systemd restarts it within 5 s and the OAK-D reopens; nodes also respawn individually | ✅ |
| F3 | Camera hung at start-up without internet (model zoo) | M/H | **not a failure:** with all HTTP blocked DepthAI logged `Internet is available: false` and used the cache | absolute cache path (previous fix) | ✅ verified |
| F4 | Laptop got a different IP on the field network → **no video, no QGC link** (both were hard-coded to 192.168.1.207) | H/H | config hard-coded the IP | QGC link: mavlink-router endpoint in **Server** mode (QGC connects to the Pi). Video: `mavlink_listener` learns the laptop's IP from QGC packets on UDP 14560 and `camera_node` retargets the stream live (`gcs_host: auto`). QGC must send there before the first selection: second target host `<pi>:14560` on its UDP link (G2); `preflight_check --live` warns otherwise | ✅ tested with real UDP + 📋 QGC setting |
| F5 | Wi-Fi power saving → multi-second video/telemetry stalls; home Wi-Fi absent in the field | M/M | Pi on home Wi-Fi only; netplan/networkd, no NetworkManager, no `iw` → power save never turned off | setup script installs `iw` + a networkd-dispatcher hook (or NetworkManager config); use a travel router or Pi hotspot ([SETUP.md](SETUP.md)). **Applied, verified after reboot:** kernel log shows power save enabled at boot, then disabled by the hook; `Power save: off` | ✅ 📋 |
| F6 | PX4 geofence / failsafes were never configured (doc step skipped), or the offboard-loss action was Terminate/Disarm, so a Pi brown-out dropped the drone onto the person | H/H | nothing enforced it | `drone_control` reads PX4 parameters over MAVLink and **refuses to follow** if `GF_ACTION` is None/Warning, a fence is 0, or `COM_OBL_RC_ACT` is Terminate/Disarm; warns on RTL altitude vs fence, Stabilized offboard-loss action, battery thresholds. **This drone as found (PX4 1.13.0): both fences 0, `RTL_RETURN_ALT` 30 m, `COM_LOW_BAT_ACT` Warning** → set over MAVLink after a full parameter backup, verified after an FC reboot; drone_control now reports "PX4 safety parameters verified" | ✅ |
| F30 | Model changed between test day and field day (zoo auto-update) | M/M | during testing the zoo silently fetched a re-packaged archive under a new name (`…512x288…` → `…512x384…`; identical weights this time, nothing guarantees that next time) | pinned local archive (`model_path`), `model_auto_update: false` | ✅ |
| F28 | mavlink-router died with the serial link and stayed dead | M/H | real mavlink-router v4 exits on a serial-port error ("Critical fd … got error, exiting"); its stock unit stops retrying after 5 quick failures | drop-in `Restart=always`, `RestartSec=2`, no start limit (installed) | ✅ |
| F33 | The companion link was never where the software looked: everything assumed TELEM2 → GPIO UART, but the FC was plugged into the Pi's **USB** (`MAV_1_CONFIG` = 0, `CBRK_USB_CHK` set by the owner) → drone_control never saw PX4 | H/H | found on this drone after the reboot | setup script points mavlink-router at a USB flight controller when present (else the UART, `--fc-device` to force); preflight shows the port and FAILs if it is gone. **Verified:** drone_control locked onto PX4 over USB, `DISARMED`/`HOLD`, parameters verified | ✅ |
| F34 | Code written against the PX4 1.14 docs, vehicle runs **PX4 1.13.0** | M/H | AUTOPILOT_VERSION over MAVLink | checked against the 1.13.0 source: body-frame velocity setpoints (yaw-only rotation, vz down) and our type masks are handled, `MAV_FWDEXTSP` = 1; 1.13's `COM_OBL_RC_ACT` = -1 "Disabled" (vehicle keeps flying its last setpoint after a companion crash) now **blocks**; `COM_OBL_ACT` checked when present | ✅ |

## B. "The camera made it worse"

| # | Failure story | L/S | Evidence | Fix | Status |
|---|---|---|---|---|---|
| F8 | **OAK-D on USB 2**: the 720p BGR video saturates the link and starves the tracker | H/H | `UsbSpeed.HIGH`; tracker **9.4 Hz** with the old stream | NV12 stream (half the bytes) + USB2 profile 960x540@20 + warning on the video → **20.2 Hz** measured | ✅ |
| F31 | Overlay and the operator's box were misaligned with the detector (4:3 detector, 16:9 video) — since the original code | H/M | template match: video = rows 0.125–0.875 of the detector frame | `frame_mapping.py`; all comparisons/drawing mapped | ✅ |
| F7 | OAK-D mounted upside down for clearance → left/right inverted → drone spins away | M/H | (sign errors already broke this project once) | `camera_upside_down` flips image, boxes and spatial axes; orientation check in the procedure | ✅ 📋 |
| F16 | In a group the tracker **swapped IDs** and the drone followed a stranger | M/H | SHORT_TERM_IMAGELESS tracker is IoU-based | lock rejects physically impossible jumps (image or depth) → LOST → operator reselects | ✅ |
| F17 | Depth hit the background for a frame → drone surged toward the person | M/H | stereo outliers are common at box edges | asymmetric outlier gate: "farther" jumps must persist 3 frames; "closer" trusted at once | ✅ |
| F20 | OAK-D dropped off USB (brown-out) → camera node silently dead, drone hovering with no explanation | M/M | worker thread just exited | camera exits → respawn; `drone_control` detects silence → "camera offline" to QGC; cannot enable without camera | ✅ |
| F22 | The one laptop with the custom QGC was not available | M/M | target selection only via custom QGC | `/vision/select_center_target` service (point the drone at the person) | ✅ |
| F32 | OAK-D powered only by the Pi's USB → it browns out whenever its cameras start and reconnects every ~2 s; no tracking at all | H/H | **observed** once the FMUK66 (with its GPS) was also running on the Pi's USB power: 100 OAK-D reconnects in 4 min, `X_LINK_ERROR`; the OAK-D has no external supply connected | external 5 V supply (BEC) for the OAK-D; `preflight_check --live` counts the reconnects and FAILs with the cause; follow cannot be enabled while the camera is silent | 📋 ✅ detection |

## C. "It did something dangerous in the air"

| # | Failure story | L/S | Fix | Status |
|---|---|---|---|---|
| F15 | Person walked/ran at the drone → contact at head height | M/H | inside `min_distance` the drone backs off **and climbs** (`escape_climb_speed_mps`, capped by the ceiling) | ✅ |
| F13 | GPS glitch / EKF reset shifted the local frame → absolute hold point now meters away → drone lurched | M/H | position jumps detected in `px4_link`; hold point re-captured; QGC told | ✅ |
| F14 | Pilot engaged Offboard far from home / above the band while follow was off → drone flew itself back | M/M | when follow is disabled the hold point is exactly where the vehicle is (no clamping) | ✅ |
| F18 | Ground rose (slope) under a constant "height above home" → too low | M/H | with a downward rangefinder, clearance below 0.5 m forces a climb (overrides the ceiling); without one QGC is told "no rangefinder: flat ground only"; `require_rangefinder` option | ✅ 📋 |
| F19 | drone_control restarted while still in Offboard → resumed following without consent | M/H | follow is only enabled on an **observed** switch into Offboard; initial state never counts | ✅ |
| F26 | A phone/laptop on the Wi-Fi sent one packet to the drone_control port → it joined the PX4 link, received every command and could inject fake autopilot telemetry | L/H | drone_control listened on 0.0.0.0:14540, and a pymavlink UDP server sends to every address it ever heard from; it now listens on 127.0.0.1 only (mavlink-router is local) | ✅ |

## D. "The system kept getting in the way"

| # | Failure story | L/S | Fix | Status |
|---|---|---|---|---|
| F10 | Enabling needed an SSH service call over flaky Wi-Fi | H/M | `enable_on_offboard`: the pilot's Offboard switch is the consent; same pre-checks; reasons sent to QGC | ✅ |
| F12 | Gusts tripped the "not following setpoints" check → follow kept switching itself off | M/M | two-level authority check: instant doubt only defers mode commands; disable needs 0.5 s persistence | ✅ |
| F21 | Operator could not tell what the system was doing or why it refused | H/M | status strip on the video (state, mode, range, PX4 config, Pi health, USB), STATUSTEXT for every rejection/failsafe | ✅ |
| F11 | Another ROS 2 laptop on the same Wi-Fi (domain 0) published `/vision/person_tracking` or called the enable service | M/H | `ROS_LOCALHOST_ONLY=1`, domain 42 in the service and `.bashrc`; preflight warns | 🛠 ✅ |
| F9 | Pi under-voltage/throttling from the drone's 5 V supply → glitches | M/M | in-flight monitor (vcgencmd) → QGC warnings; preflight FAILs on under-voltage | ✅ 📋 |
| F27 | VS Code Remote stayed connected to the Pi in the field → tracking and control starved | M/H | measured on this Pi: VS Code server + Pylance → load 18 on 4 cores, 512 MB RAM available, swap in use; preflight WARNs while VS Code is attached and FAILs below 300 MB RAM; procedure: disconnect before flying | ✅ 📋 |

## E. "Afterwards nobody could tell what happened"

| # | Failure story | Fix | Status |
|---|---|---|---|
| F23 | No flight data | `flight_recorder`: rosbag of status, tracking, selections and all node log messages from arming until 10 s after disarm, kept through a link loss (`~/drone_vision_logs/flight_*`); verified it closes cleanly on shutdown and even when the recorder is SIGKILLed | ✅ |
| F25 | The SD card filled up on the bench and the stack failed on the next field day | the always-on recording measured 9 KB/s ≈ 780 MB/day (10 GB free ≈ 2 weeks); now recording only while armed, oldest flights deleted beyond 2 GB, node log files deleted after 14 days; preflight checks free space | ✅ |
| F24 | First real test was in the field | `preflight_check`, closed-loop tests, bench run with `fake_px4`; staged test plan below | ✅ 📋 |

## F. Operational risks (no code fix possible)

* **SD-card corruption** from cutting power without shutdown — power the Pi from a proper BEC,
  shut down (`sudo poweroff`) before unplugging, keep a spare imaged card (on a fresh image,
  `setup_companion.sh` restores the serial port, Wi-Fi, services and OAK-D udev rule; copy
  `~/.local/share/drone_vision/models/` across so the pinned model comes along).
* **Compass interference** from the Pi, OAK-D and cables — recalibrate with the payload
  installed; PX4 must show no compass warnings with the Pi and OAK-D powered and running.
* **Vibration** blurs the camera → missed detections — soft-mount the OAK-D.
* **Wi-Fi range** — the Pi's on-board antenna is weak; walk to the edge of the 30 m geofence
  with the video running before flying. Keep RC as the primary control link
  (`COM_RCL_EXCEPT` must *not* exempt Offboard).
* **Regulations** — flying a few metres from people needs the appropriate permissions
  (e.g. FAA Part 107 operations-over-people rules); fly only over consenting participants.
* **Open Wi-Fi** (F29) — MAVLink and the TARGET/heartbeat port (UDP 14560) are
  unauthenticated: on an open network anyone could select a target or pull the video to
  their own laptop. Use a WPA2-protected field network.
* **Battery** — the Pi and OAK-D are powered from the flight pack; measure hover time with the
  payload installed and set the battery thresholds from that.

## G. "The ground station broke it" — custom QGC fork

Read from the fork's source (`src/FlightDisplay/TrackingManager.cpp`, `RoiSelector.qml`,
`FlyView.qml`, `src/Settings/App.SettingsGroup.json`). The real fixes belong in the QGC fork,
which could not be built or pushed from the Pi; the Pi side already accepts every fixed
variant, and the mitigations below work with the fork as it is.

| # | Failure story | L/S | Evidence in the fork | Mitigation now | Fix in the QGC fork |
|---|---|---|---|---|---|
| G1 | Operator draws boxes, nothing happens | H/H | `sendROIToVehicle` begins with `FORCE UDP MODE FOR TESTING`: the box is only sent as a UDP packet to `roiUdpTargetIP`:14560, which defaults to `127.0.0.1` and is parsed by `QHostAddress` (literal IPs only). A field laptop with default settings, or a Pi with a new IP, sends selections nowhere | fixed Pi IP + set `roiUdpTargetIP` ([SETUP.md](SETUP.md) §5); check the `LOCKED` banner on the bench | remove that 4-line block so the existing vehicle-link branch runs: with QGC connected through the Pi (as documented) the box then travels over the MAVLink link, and mavlink-router relays it to `mavlink_listener` (verified on the bench with mavlink-router v4 and this config) — no Pi IP in QGC's settings |
| G2 | No video until a person has been selected, and no selection without video | H/H | nothing but the box is sent to 14560, so the Pi learns the laptop's IP only from the first selection | second target host `<pi>:14560` on QGC's UDP link (QGC heartbeats there at 1 Hz); `preflight_check --live` warns if QGC was not heard | none needed with that setting |
| G3 | Box lands beside the person → wrong person locked in a group | M/H | `RoiSelector` fills `videoControl` and normalizes by its size, but QGC draws the 16:9 picture inside it with fit/crop/letterbox depending on window shape and the video-fit setting | verify the locked box on the video before Offboard; `/vision/select_center_target` | normalize by the painted video rectangle (the aspect/fit logic of `FlightDisplayViewVideo.qml`) instead of the widget |
| G4 | Selection lost on Wi-Fi | M/L | one unacknowledged datagram per selection | the `SEARCHING`/`LOCKED` banner is the acknowledgement: redraw if none appears | send 2–3 copies (duplicates are dropped) |

## Staged field-test plan (each stage passes before the next)

1. `colcon test` green; `deploy/setup_companion.sh` run; reboot; `preflight_check` 0 FAIL.
2. Bench, props off, real PX4 on its USB or TELEM2 link, field laptop's QGC set up per [SETUP.md](SETUP.md)
   §5: `preflight_check --live` 0 FAIL with `GCS PASS`; draw a box on a person in QGC →
   `LOCKED` banner on that person (also with the QGC window un-maximized, G3); person steps to
   the drone's right → `ros2 topic echo /vision/person_tracking` shows `x_m` > 0 and the box
   moves right (camera orientation); arm props-off and switch to Offboard → QGC shows
   `DV: not following: vehicle is on the ground - take off first`; flip back to Position.
3. PX4 SITL + `sim_follow.launch.py` (no camera) incl. RC takeover and target-loss failsafe.
4. Tethered hover, then free flight over flat open ground with an RC safety pilot,
   at 1.5 m and 2 m standoff, one person, no bystanders.
