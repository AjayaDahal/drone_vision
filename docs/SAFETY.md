# Safety model — drone_vision follow-me

> **Status:** verified with unit tests, closed-loop tests against a MAVLink vehicle stand-in
> (`fake_px4`), a real-time bench run of the full ROS stack, OAK-D hardware runs, a live
> `preflight_check`, and a bench link to this drone's real flight controller (FMUK66, PX4
> 1.13.0, over USB through mavlink-router: telemetry, home, mode and PX4 safety parameters
> verified). **It has not been flown.** Next steps, in order: props-off bench with the
> real PX4 → PX4 SITL → tethered flight → open-field flight with an RC safety pilot
> ([PREMORTEM.md](PREMORTEM.md), staged test plan).

## 1. Layers of protection

| Layer | Enforced by | Works if the Pi / node / Wi-Fi dies? |
|---|---|---|
| Geofence (horizontal + vertical), battery failsafes, offboard-loss action, RC kill switch | **PX4 parameters** (see [SETUP.md](SETUP.md)) | **Yes** — configure these first |
| Those PX4 parameters are read back over MAVLink; unsafe values block follow mode | `drone_control` (`require_px4_safety_params`) | — |
| Altitude band, soft geofence, min-distance back-off + climb, speed/accel limits | `drone_control` control law | No |
| Failsafe → PX4 HOLD (target lost, telemetry stale, hard limits, battery) | `drone_control` state machine | No |
| Pilot takeover (switch out of OFFBOARD) | PX4 + `drone_control` (disables itself) | Yes |

The companion computer is a *second* layer. PX4's own failsafes must be configured so the
aircraft is safe even when everything on the Pi has crashed.

## 2. When does drone_control move the vehicle?

Only while **all** of these hold:

1. tracking enabled — by the pilot **switching PX4 into OFFBOARD** (`enable_on_offboard`,
   default) or by `/vision/enable_tracking` — and the enable pre-checks passed. Only an
   *observed* switch counts: if drone_control (re)starts while PX4 is already in OFFBOARD it
   holds position and waits for the pilot to re-engage OFFBOARD;
2. autopilot HEARTBEAT received within `link_timeout_s` (only PX4's own heartbeat counts —
   QGC's heartbeat, which claims "armed", is ignored);
3. vehicle armed and **PX4 in OFFBOARD** (engaged by the pilot — the node never engages it);
4. no failsafe pending, and the vehicle is following our setpoints (authority check: moving
   faster than we could have commanded only defers mode requests at first; follow is switched
   off when it persists for `authority_persistence_s`, 0.5 s, so a gust does not end it).

While armed with a live link it streams one setpoint per control tick (20 Hz, PX4 requires
≥ 2 Hz proof-of-life): zero velocity outside OFFBOARD (ignored by PX4); in OFFBOARD without a
target a fixed **position hold** (clamped into the altitude band and geofence while follow is
enabled, exactly where the vehicle is while follow is disabled, re-captured after a PX4
position reset); follow velocities while tracking.

**Enable pre-checks:** link alive, armed, not on the ground, fresh local position/attitude,
home known, altitude inside the band, inside the geofence (minus margin), battery ≥
`battery_warn_percent` (unknown battery is allowed, with a warning), GPS fix/satellites when
`require_gps` is true, **PX4 safety parameters OK** (fence action/limits, offboard-loss action
not Terminate/Disarm), **camera_node publishing**, downward rangefinder data when
`require_rangefinder` is true. Each refusal is sent to QGC as `DV: not following: <reason>`.

## 3. Follow behaviour (all limits are parameters in `config/drone_vision.yaml`)

| Behaviour | Default |
|---|---|
| Horizontal standoff from the person (horizontal range, not slant range) | 2.0 m |
| Inside `min_distance_m` → retreat at ≥ `backoff_speed_mps` (never approach) | 1.0 m / 0.5 m/s |
| … and climb at `escape_climb_speed_mps` (up to the ceiling) | 0.4 m/s |
| Max forward / backward speed | 1.0 / 1.0 m/s |
| Person's own motion is fed forward (no trailing lag when they walk) | gain 1.0 |
| Heading: yaw toward the person (no sideways strafing) | ≤ 30 °/s |
| Vertical: hold `target_altitude_m` above home (or `center_target` mode) | 1.5 m |
| Altitude band, enforced every tick in NED (climb = negative vz) | 0.91–3.05 m |
| With a downward rangefinder: climb whenever ground clearance < `min_ground_clearance_m` | 0.5 m |
| Soft geofence: outward velocity removed near the boundary | 30 m (−3 m margin) |
| Acceleration limit | 1.0 m/s² |
| Depth outliers: a sudden *farther* reading must persist before it is believed; *closer* readings count at once | 1.5 m / 3 frames |
| Identity guard: only the selected track ID is followed; if it jumps further than physically possible (tracker ID swap) → LOST, accepted again only where the person could plausibly be | 0.25 image + 0.5/s, 2 m + 2 m/s |

## 4. Failsafes (only while drone_control is in control, i.e. in OFFBOARD)

| Trigger | Action |
|---|---|
| Target lost | hold position immediately; after `target_lost_timeout_s` (15 s) → PX4 **HOLD**, tracking off |
| camera_node silent for `camera_timeout_s` (2 s) | `DV: camera offline - holding`; then as target lost (the node is respawned) |
| Local position / attitude telemetry stale or home unknown | PX4 HOLD |
| Altitude more than `altitude_violation_margin_m` outside the band | PX4 HOLD |
| Outside `geofence_radius_m` | PX4 HOLD |
| Battery below `battery_critical_percent` (unknown = not critical) | PX4 HOLD |
| GPS degraded (`require_gps`) | PX4 HOLD |
| PX4 position reset / GPS jump (local frame shifts) | hold point re-captured, `DV: position jump: hold point reset` |
| Vehicle moving faster than we could have commanded, for 0.5 s | tracking off, **no** mode change (PX4/pilot is flying) |
| PX4 leaves OFFBOARD (pilot, RTL, Land, PX4 failsafe) | tracking off, node never sends mode commands |
| Autopilot link lost | tracking off, setpoint stream stops → PX4 offboard-loss action (`COM_OBL_RC_ACT`) |
| Pi under-voltage, throttling or CPU ≥ 80 °C | `DV: Pi …` warning + video status strip (no flight action) |
| drone_control shutting down while in OFFBOARD | requests PX4 HOLD on the way out |

Mode changes use `MAV_CMD_DO_SET_MODE` with PX4's encoding (param1 = custom-mode flag,
param2 = main mode, param3 = sub mode; HOLD = 4/3) and are retried until PX4 acknowledges and
reports the new mode. Every failsafe is also sent to QGC as a `STATUSTEXT` (prefix `DV:`).

## 5. Known limitations — read before flying

* **No obstacle sensing.** Backing away from the person is blind; fly in open space.
* A person walking **toward** the drone faster than `max_backward_speed_mps` closes the gap;
  the escape climb stops at the altitude ceiling.
* **Camera geometry:** with a *level* OAK-D the person drops out of view at close range if the
  drone flies above head height (at 1.8 m altitude: lost below ~1.4 m range; at 1.5 m: ~0.6 m).
  Either fly below head height (default 1.5 m) or tilt the camera down and set
  `camera_pitch_deg` to the measured tilt.
* **Without a downward rangefinder altitude is height above home**: fly over flat ground only
  (QGC is told so when follow starts; `require_rangefinder: true` makes it mandatory).
* PX4 reports mode changes in its 1 Hz HEARTBEAT; the authority check covers the gap.
* Stereo depth beyond ~6 m is coarse; without depth the drone only turns toward the person.
* `battery_critical_percent` must stay **above** PX4's `BAT_CRIT_THR`, otherwise PX4's own
  battery action and this node's HOLD request can race.
* PX4 parameters are checked when follow is enabled (and re-read every 30 s), not enforced
  mid-flight.
* Target selection uses the custom QGC build, which has known field problems
  ([PREMORTEM.md](PREMORTEM.md) G1–G4) — always check the locked box is on the right person.
  Fallback: point the drone at the person and call `/vision/select_center_target`.
* The geofence is relative to PX4's **home** position (set at arming); arm where you take off.
* Operational risks without a software fix (SD card, compass, vibration, Wi-Fi range,
  regulations): [PREMORTEM.md](PREMORTEM.md) section F.

## 6. Operator procedure

1. Pre-flight: PX4 parameters from [SETUP.md](SETUP.md) set; RC has a kill switch and a mode
   switch with **Position** and **Offboard**. The stack starts at boot (`drone-vision` user
   service); `ros2 run drone_vision preflight_check --live` must report 0 FAIL and
   `GCS PASS`. Disconnect VS Code Remote from the Pi before flying (it takes GBs of RAM and
   much of the CPU; preflight warns).
2. Arm and take off in **Position** mode; climb to ~1.5 m (5 ft).
3. Select the person on the QGC video (or point the drone at them and call
   `/vision/select_center_target`); the overlay shows `LOCKED` and the distance — check the box
   is on the right person.
4. Flip the RC mode switch to **Offboard** → the drone follows. If a pre-check fails, QGC
   shows `DV: not following: <reason>` and the drone just holds position. (With
   `enable_on_offboard: false`, call `/vision/enable_tracking` first.)
5. **To stop at any time: flip back to Position mode.** The node disables itself immediately.
6. Watch the status strip at the bottom of the video and QGC messages (`DV: ...`).
7. After landing: the flight log (rosbag of status, tracking, selections and all node log
   messages, from arming until 10 s after disarm) is in `~/drone_vision_logs/flight_<date>-<time>`.
