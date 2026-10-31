# Published by drone_control on every control tick (20 Hz).

std_msgs/Header header

# Link / vehicle
bool link_ok                    # autopilot HEARTBEAT received within link_timeout_s
bool armed
string flight_mode              # PX4 mode name decoded from HEARTBEAT.custom_mode, e.g. "OFFBOARD", "POSCTL", "HOLD"
bool offboard                   # true when PX4 is in OFFBOARD mode

# Node state
bool tracking_enabled           # set by /vision/enable_tracking or by switching PX4 to OFFBOARD
string state                    # DISABLED | NOT_IN_OFFBOARD | HOLD | TRACKING | FAILSAFE | NO_LINK | DISARMED
string last_event               # most recent failsafe / takeover / rejection reason

# Readiness
bool px4_config_ok              # PX4 safety parameters read and acceptable
string px4_config_issues        # blocking problems and warnings about PX4's own safety setup
bool camera_ok                  # PersonTracking received within camera_timeout_s
string health_warnings          # companion computer power / thermal problems right now

# Telemetry (NaN when unknown)
float32 altitude_m              # height above home (up positive)
float32 distance_from_home_m    # horizontal distance from home
float32 battery_percent         # -1 when the autopilot reports "unknown"
float32 ground_clearance_m      # downward DISTANCE_SENSOR reading

# Vehicle pose in the PX4 local NED frame (NaN when unknown)
float32 x_ned
float32 y_ned
float32 z_ned
float32 yaw_rad

# Target and last command (NaN when not tracking)
float32 target_range_m          # horizontal range to target
float32 target_bearing_rad      # positive = target is to the right
float32 cmd_vx                  # body frame forward, m/s
float32 cmd_vy                  # body frame right, m/s
float32 cmd_vz                  # NED down, m/s (negative = climb)
float32 cmd_yaw_rate            # rad/s, positive = clockwise (turn right)
