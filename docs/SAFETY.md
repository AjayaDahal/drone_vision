# Safety model — drone_vision follow-me

> **Status:** verified with unit tests, closed-loop tests against a MAVLink vehicle stand-in
> (`fake_px4`), a real-time bench run of the full ROS stack, and an OAK-D smoke test.
> **It has not been flown.** Next steps, in order: PX4 SITL → tethered flight → open-field
> flight with an RC safety pilot.

## 1. Layers of protection

| Layer | Enforced by | Works if the Pi / node / Wi-Fi dies? |
|---|---|---|
| Geofence (horizontal + vertical), battery failsafes, offboard-loss action, RC kill switch | **PX4 parameters** (see [SETUP.md](SETUP.md)) | **Yes** — configure these first |
| Altitude band, soft geofence, min-distance back-off, speed/accel limits | `drone_control` control law | No |
| Failsafe → PX4 HOLD (target lost, telemetry stale, hard limits, battery) | `drone_control` state machine | No |
| Pilot takeover (switch out of OFFBOARD) | PX4 + `drone_control` (disables itself) | Yes |

The companion computer is a *second* layer. PX4's own failsafes must be configured so the
aircraft is safe even when everything on the Pi has crashed.

## 2. When does drone_control move the vehicle?

Only while **all** of these hold:

1. tracking enabled via `/vision/enable_tracking` (pre-checks below passed);
2. autopilot HEARTBEAT received within `link_timeout_s` (only PX4's own heartbeat counts —
   QGC's heartbeat, which claims "armed", is ignored);
3. vehicle armed and **PX4 in OFFBOARD** (engaged by the pilot — the node never engages it);
4. no failsafe pending, and the vehicle is following our setpoints (authority check).

While armed with a live link it streams one setpoint per control tick (20 Hz, PX4 requires
≥ 2 Hz proof-of-life): zero velocity outside OFFBOARD (ignored by PX4), a fixed **position
hold** in OFFBOARD without a target, and follow velocities while tracking.

**Enable pre-checks:** link alive, armed, not landed, fresh local position/attitude, home
known, altitude inside the band, inside the geofence (minus margin), battery ≥
`battery_warn_percent` (unknown battery is allowed, with a warning), GPS fix/satellites when
`require_gps` is true.

## 3. Follow behaviour (all limits are parameters in `config/drone_vision.yaml`)

| Behaviour | Default |
|---|---|
| Horizontal standoff from the person (horizontal range, not slant range) | 2.0 m |
| Inside `min_distance_m` → retreat at ≥ `backoff_speed_mps` (never approach) | 1.0 m / 0.5 m/s |
| Max forward / backward speed | 1.0 / 1.0 m/s |
| Person's own motion is fed forward (no trailing lag when they walk) | gain 1.0 |
| Heading: yaw toward the person (no sideways strafing) | ≤ 30 °/s |
| Vertical: hold `target_altitude_m` above home (or `center_target` mode) | 1.5 m |
| Altitude band, enforced every tick in NED (climb = negative vz) | 0.91–3.05 m |
| Soft geofence: outward velocity removed near the boundary | 30 m (−3 m margin) |
| Acceleration limit | 1.0 m/s² |

## 4. Failsafes (only while drone_control is in control, i.e. in OFFBOARD)

| Trigger | Action |
|---|---|
| Target lost | hold position immediately; after `target_lost_timeout_s` (15 s) → PX4 **HOLD**, tracking off |
| Local position / attitude telemetry stale or home unknown | PX4 HOLD |
| Altitude more than `altitude_violation_margin_m` outside the band | PX4 HOLD |
| Outside `geofence_radius_m` | PX4 HOLD |
| Battery below `battery_critical_percent` (unknown = not critical) | PX4 HOLD |
| GPS degraded (`require_gps`) | PX4 HOLD |
| Vehicle moving faster than we could have commanded | tracking off, **no** mode change (PX4/pilot is flying) |
| PX4 leaves OFFBOARD (pilot, RTL, Land, PX4 failsafe) | tracking off, node never sends mode commands |
| Autopilot link lost | tracking off, setpoint stream stops → PX4 offboard-loss action (`COM_OBL_RC_ACT`) |
| drone_control shutting down while in OFFBOARD | requests PX4 HOLD on the way out |

Mode changes use `MAV_CMD_DO_SET_MODE` with PX4's encoding (param1 = custom-mode flag,
param2 = main mode, param3 = sub mode; HOLD = 4/3) and are retried until PX4 acknowledges and
reports the new mode. Every failsafe is also sent to QGC as a `STATUSTEXT` (prefix `DV:`).

## 5. Known limitations — read before flying

* **No obstacle sensing.** Backing away from the person is blind; fly in open space.
* A person walking **toward** the drone faster than `max_backward_speed_mps` closes the gap.
* **Camera geometry:** with a *level* OAK-D the person drops out of view at close range if the
  drone flies above head height (at 1.8 m altitude: lost below ~1.4 m range; at 1.5 m: ~0.6 m).
  Either fly below head height (default 1.5 m) or tilt the camera down and set
  `camera_pitch_deg` to the measured tilt.
* PX4 reports mode changes in its 1 Hz HEARTBEAT; the authority check covers the gap.
* Stereo depth beyond ~6 m is coarse; without depth the drone only turns toward the person.
* `battery_critical_percent` must stay **above** PX4's `BAT_CRIT_THR`, otherwise PX4's own
  battery action and this node's HOLD request can race.
* Target selection uses the custom QGC `DEBUG_FLOAT_ARRAY "TARGET"` message.
* The geofence is relative to PX4's **home** position (set at arming); arm where you take off.

## 6. Operator procedure

1. Pre-flight: PX4 parameters from [SETUP.md](SETUP.md) set; RC has a kill switch and a mode
   switch with **Position** and **Offboard**; props-off bench test of the whole chain.
2. On the Pi: `ros2 launch drone_vision person_tracking.launch.py`.
3. Arm and take off in **Position** mode; climb to ~1.5 m (5 ft).
4. Select the person on the QGC video; the overlay shows `LOCKED` and the distance.
5. Enable: `ros2 service call /vision/enable_tracking std_srvs/srv/SetBool "{data: true}"`
   (it reports exactly which pre-check failed, if any).
6. Flip the RC mode switch to **Offboard** → the drone follows.
7. **To stop at any time: flip back to Position mode.** The node disables itself immediately.
8. Watch `ros2 topic echo /drone_control/status` and QGC messages (`DV: ...`).
