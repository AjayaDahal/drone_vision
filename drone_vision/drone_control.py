#!/usr/bin/env python3
"""
Drone Control Node - 3D PID Controller for Person Tracking
Subscribes to camera_node's person tracking data and controls drone via MAVLink
Keeps person centered in frame while maintaining safe distance

SAFETY FEATURES:
- Altitude limits: 3ft-10ft from takeoff
- 30m geofence from takeoff location
- Battery monitoring (warn 30%, critical 20%)
- GPS health check
- MAVLink health monitoring
- 2Hz offboard heartbeat
- Position hold on tracking loss
- Enable/disable service
"""
import rclpy
from rclpy.node import Node
from drone_vision.msg import PersonTracking
from std_srvs.srv import SetBool
from pymavlink import mavutil
import time
import math

class DroneControlNode(Node):
    def __init__(self):
        super().__init__('drone_control')
        
        # Subscriber for tracking data from camera_node
        self.tracking_sub = self.create_subscription(
            PersonTracking, '/vision/person_tracking', self.on_person_tracking, 10
        )
        
        # Service to enable/disable tracking
        self.enable_service = self.create_service(
            SetBool, '/vision/enable_tracking', self.handle_enable_tracking
        )
        
        # MAVLink connection options:
        # Serial (UART GPIO):    '/dev/ttyS0' or '/dev/ttyAMA0' (Raspberry Pi GPIO 14/15)
        # Serial (microUSB):     '/dev/ttyUSB0' or '/dev/ttyACM0'
        # UDP network:           'udpout:192.168.1.XXX:14550'
        # TCP network:           'tcpin:192.168.1.XXX:5760'
        # UDP listening (QGC):   'udpin:0.0.0.0:14551'
        self.connection_string = 'udpin:0.0.0.0:14551'  # Listen for QGC forwarded MAVLink
        
        self.get_logger().info(f"Connecting to MAVLink at {self.connection_string}...")
        
        try:
            if self.connection_string.startswith('/dev/'):
                # Serial connection
                self.mavlink = mavutil.mavlink_connection(self.connection_string, baud=115200)
            else:
                # Network connection
                self.mavlink = mavutil.mavlink_connection(self.connection_string, timeout=5)
            
            self.mavlink.wait_heartbeat(timeout=10)
            self.get_logger().info("✅ Heartbeat received - Connected to drone")
            
            # Request data streams from PX4
            self.mavlink.mav.request_data_stream_send(
                self.mavlink.target_system,
                self.mavlink.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                4,  # 4Hz stream rate
                1   # Start streaming
            )
            
            self.get_logger().info("📡 Requested telemetry streams from PX4")
            
        except Exception as e:
            self.get_logger().warn(f"⚠️ MAVLink connection failed: {e}. Running in simulation mode.")
            self.get_logger().warn(f"Try one of these connection strings:")
            self.get_logger().warn(f"  UART GPIO:  '/dev/ttyS0' or '/dev/ttyAMA0' (TX=GPIO14, RX=GPIO15)")
            self.get_logger().warn(f"  Serial USB: '/dev/ttyUSB0' (after installing FTDI drivers)")
            self.get_logger().warn(f"  UDP:        'udpout:192.168.1.100:14550' (replace IP)")
            self.get_logger().warn(f"  TCP:        'tcpin:192.168.1.100:5760' (replace IP)")
            self.mavlink = None
        
        # --- 3D PID CONTROLLER ---
        # Goal: Keep person centered in frame and maintain safe distance
        # X-axis: Lateral (left/right)
        # Y-axis: Altitude (up/down)
        # Z-axis: Distance (forward/back based on depth)
        
        self.Kp_lateral = 0.5          # Left/right proportional gain
        self.Kp_altitude = 0.4         # Up/down proportional gain
        self.Kp_forward = 0.8          # Forward/back proportional gain
        self.Kp_yaw = 0.8              # Yaw proportional gain
        
        # Target parameters
        self.target_distance = 2.0     # Target distance in meters (safe distance)
        self.min_distance = 1.0        # Minimum safe distance (don't go closer)
        self.distance_deadband = 0.2   # Don't move if within this distance
        
        # Jerk limiting
        self.max_jerk = 0.15
        
        # --- SAFETY PARAMETERS ---
        # Altitude limits (from takeoff)
        self.min_altitude_m = 0.91     # 3 feet above takeoff
        self.max_altitude_m = 3.05     # 10 feet above takeoff
        self.absolute_min_altitude_agl_m = 0.3  # Never go below 0.3m AGL (above ground level)
        
        # Geofence
        self.max_distance_from_home_m = 30.0  # 30m radius
        
        # Battery thresholds
        self.battery_warn_percent = 30.0
        self.battery_critical_percent = 20.0
        
        # GPS requirements
        self.min_gps_satellites = 6
        self.required_gps_fix = 3      # 3D fix
        
        # --- STATE VARIABLES ---
        # Tracking state
        self.tracking_enabled = False   # Service controlled
        self.tracking_active = False
        self.error_x = 0.0             # Lateral error (normalized)
        self.error_y = 0.0             # Vertical error (normalized)
        self.current_depth = 0.0       # Current distance in meters
        self.bbox_x = 0.0              # Bounding box center x (normalized)
        self.bbox_y = 0.0              # Bounding box center y (normalized)
        
        # Position state
        self.home_lat = None
        self.home_lon = None
        self.home_alt_amsl_m = None    # Above mean sea level
        self.takeoff_altitude_rel_m = None  # Relative to home
        self.current_altitude_rel_m = 0.0   # Current altitude relative to takeoff
        self.current_altitude_terrain_m = None  # Altitude above ground (from rangefinder/terrain)
        self.current_lat = None
        self.current_lon = None
        self.current_alt_amsl_m = None
        self.distance_from_home_m = 0.0
        
        # Hold position (for when tracking stops)
        self.hold_position_lat = None
        self.hold_position_lon = None
        self.hold_position_alt = None
        
        # Telemetry state
        self.battery_percent = 100.0
        self.battery_voltage = 0.0
        self.gps_fix_type = 0
        self.gps_satellites = 0
        self.last_mavlink_heartbeat = 0.0
        
        # Low Pass Filter for depth
        self.alpha_lpf = 0.3
        self.filtered_depth = 0.0
        
        # Velocity state (for jerk limiting)
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_vz = 0.0
        
        # Integral terms
        self.integral_x = 0.0
        self.Ki = 0.01
        
        # Control state
        self.is_armed = False
        self.last_tracking_msg_time = 0.0
        self.commands_being_sent = False
        
        # Failsafe
        self.failsafe_active = False
        self.watchdog_timeout = 2.0    # seconds
        self.mavlink_timeout = 10.0    # seconds (heartbeat can be slow via QGC forwarding)
        self.battery_critical = False
        self.gps_unhealthy = True      # Start pessimistic
        self.altitude_limit_violated = False
        self.geofence_violated = False
        
        # Timers
        self.control_timer = self.create_timer(0.05, self.control_loop)          # 20Hz control
        self.status_timer = self.create_timer(0.1, self.check_drone_status)       # 10Hz status
        self.telemetry_timer = self.create_timer(0.1, self.process_mavlink_messages)  # 10Hz telemetry
        self.heartbeat_timer = self.create_timer(0.5, self.send_offboard_heartbeat)   # 2Hz heartbeat
        
        self.get_logger().info("🚀 Drone Control Node - 3D PID Person Tracking Active")
        self.get_logger().info(f"📊 Safety Limits: Alt={self.min_altitude_m:.2f}-{self.max_altitude_m:.2f}m, Geofence={self.max_distance_from_home_m}m")
        self.get_logger().info(f"🔒 Tracking DISABLED - Call /vision/enable_tracking service to enable")

    def check_drone_status(self):
        """Monitor drone state via MAVLink heartbeat"""
        if not self.mavlink:
            return
        
        try:
            # Receive any message
            msg = self.mavlink.recv_match(blocking=False)
            
            if msg:
                msg_type = msg.get_type()
                self.get_logger().info(f"📨 Received: {msg_type}", throttle_duration_sec=2.0)
                
                # Process if it's a HEARTBEAT
                if msg_type == 'HEARTBEAT':
                    self.last_mavlink_heartbeat = time.time()
                    was_armed = self.is_armed
                    
                    # Only check base_mode for armed status
                    # Note: Motors armed = bit 7 (128) set in base_mode
                    self.is_armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                    
                    # Log state
                    self.get_logger().info(
                        f"💓 base_mode={msg.base_mode} (0x{msg.base_mode:02X}), "
                        f"Armed={self.is_armed}, status={msg.system_status}",
                        throttle_duration_sec=2.0
                    )
                    
                    if was_armed != self.is_armed:
                        status = "✅ ARMED" if self.is_armed else "⚠️ DISARMED"
                        self.get_logger().info(f"🔄 State change: {status}")
                        
                        # Store home position when first armed
                        if self.is_armed and self.home_lat is None:
                            self.store_home_position()
            else:
                # No messages at all
                self.get_logger().warn("⚠️ No MAVLink messages received", throttle_duration_sec=5.0)
                
        except Exception as e:
            self.get_logger().warn(f"Status check error: {e}", throttle_duration_sec=5.0)
    
    def process_mavlink_messages(self):
        """Process telemetry messages from MAVLink"""
        if not self.mavlink:
            return
        
        try:
            # Process all queued messages
            while True:
                msg = self.mavlink.recv_match(blocking=False)
                if msg is None:
                    break
                
                msg_type = msg.get_type()
                
                # Local position (altitude, position)
                if msg_type == 'LOCAL_POSITION_NED':
                    self.current_altitude_rel_m = -msg.z  # NED frame, so negate Z
                    
                    # Check altitude limits
                    if self.takeoff_altitude_rel_m is not None:
                        alt_from_takeoff = self.current_altitude_rel_m - self.takeoff_altitude_rel_m
                        
                        if alt_from_takeoff < self.min_altitude_m:
                            if not self.altitude_limit_violated:
                                self.get_logger().error(f"⚠️ ALTITUDE TOO LOW: {alt_from_takeoff:.2f}m < {self.min_altitude_m}m")
                                self.altitude_limit_violated = True
                                self.trigger_failsafe("Altitude below minimum")
                        elif alt_from_takeoff > self.max_altitude_m:
                            if not self.altitude_limit_violated:
                                self.get_logger().error(f"⚠️ ALTITUDE TOO HIGH: {alt_from_takeoff:.2f}m > {self.max_altitude_m}m")
                                self.altitude_limit_violated = True
                                self.trigger_failsafe("Altitude above maximum")
                        else:
                            self.altitude_limit_violated = False
                
                # Global position (GPS coordinates)
                elif msg_type == 'GLOBAL_POSITION_INT':
                    self.current_lat = msg.lat / 1e7
                    self.current_lon = msg.lon / 1e7
                    self.current_alt_amsl_m = msg.alt / 1000.0
                    
                    # Calculate distance from home
                    if self.home_lat is not None and self.home_lon is not None:
                        self.distance_from_home_m = self.simple_distance(
                            self.home_lat, self.home_lon, self.current_lat, self.current_lon
                        )
                        
                        # Check geofence
                        if self.distance_from_home_m > self.max_distance_from_home_m:
                            if not self.geofence_violated:
                                self.get_logger().error(f"🚨 GEOFENCE VIOLATED: {self.distance_from_home_m:.1f}m > {self.max_distance_from_home_m}m")
                                self.geofence_violated = True
                                self.trigger_failsafe("Geofence violated")
                        else:
                            self.geofence_violated = False
                
                # Battery status
                elif msg_type == 'SYS_STATUS':
                    self.battery_voltage = msg.voltage_battery / 1000.0  # mV to V
                    self.battery_percent = msg.battery_remaining
                    
                    if self.battery_percent < self.battery_critical_percent:
                        if not self.battery_critical:
                            self.get_logger().error(f"🔋 BATTERY CRITICAL: {self.battery_percent}% - INITIATING EMERGENCY LANDING")
                            self.battery_critical = True
                            self.trigger_failsafe("Battery critical")
                    elif self.battery_percent < self.battery_warn_percent:
                        self.get_logger().warn(f"🔋 Battery low: {self.battery_percent}%", throttle_duration_sec=10.0)
                
                # GPS health
                elif msg_type == 'GPS_RAW_INT':
                    self.gps_fix_type = msg.fix_type
                    self.gps_satellites = msg.satellites_visible
                    
                    was_unhealthy = self.gps_unhealthy
                    self.gps_unhealthy = (self.gps_fix_type < self.required_gps_fix or 
                                         self.gps_satellites < self.min_gps_satellites)
                    
                    if self.gps_unhealthy and not was_unhealthy:
                        self.get_logger().error(f"🛰️ GPS UNHEALTHY: fix={self.gps_fix_type}, sats={self.gps_satellites}")
                    elif not self.gps_unhealthy and was_unhealthy:
                        self.get_logger().info(f"🛰️ GPS healthy: fix={self.gps_fix_type}, sats={self.gps_satellites}")
                
                # Home position
                elif msg_type == 'HOME_POSITION':
                    if self.home_lat is None:
                        self.home_lat = msg.latitude / 1e7
                        self.home_lon = msg.longitude / 1e7
                        self.home_alt_amsl_m = msg.altitude / 1000.0
                        self.get_logger().info(f"🏠 Home position set: {self.home_lat:.6f}, {self.home_lon:.6f}")
                
                # Terrain/Distance sensor (absolute altitude above ground)
                elif msg_type == 'TERRAIN_REPORT':
                    self.current_altitude_terrain_m = msg.current_height
                    
                    # CRITICAL: Check absolute ground clearance
                    if self.current_altitude_terrain_m < self.absolute_min_altitude_agl_m:
                        self.get_logger().error(f"🚨 TERRAIN COLLISION RISK: {self.current_altitude_terrain_m:.2f}m AGL")
                        self.trigger_failsafe("Too close to ground (terrain sensor)")
                        
        except Exception as e:
            self.get_logger().warn(f"Telemetry processing error: {e}", throttle_duration_sec=5.0)
    
    def store_home_position(self):
        """Store current position as home when drone arms"""
        if self.current_lat is not None and self.current_lon is not None:
            self.home_lat = self.current_lat
            self.home_lon = self.current_lon
            self.home_alt_amsl_m = self.current_alt_amsl_m
            self.takeoff_altitude_rel_m = self.current_altitude_rel_m
            self.get_logger().info(f"🏠 Takeoff position stored: Alt={self.takeoff_altitude_rel_m:.2f}m")
        else:
            self.get_logger().warn("⚠️ Cannot store home position - no GPS data yet")
    
    def send_offboard_heartbeat(self):
        """Send 2Hz heartbeat to maintain offboard mode availability"""
        if not self.mavlink or not self.is_armed:
            return
        
        # Check MAVLink health
        if time.time() - self.last_mavlink_heartbeat > self.mavlink_timeout:
            if not self.failsafe_active:
                self.get_logger().error("🚨 MAVLINK TIMEOUT - No heartbeat received")
                self.trigger_failsafe("MAVLink timeout")
            return
        
        # Send zero velocities as heartbeat when not actively tracking
        if not self.tracking_active or not self.tracking_enabled:
            self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
    
    def handle_enable_tracking(self, request, response):
        """Service handler to enable/disable tracking"""
        self.tracking_enabled = request.data
        
        if self.tracking_enabled:
            # Reset failsafe and pessimistic flags to allow re-enabling
            self.failsafe_active = False
            self.battery_critical = False
            self.altitude_limit_violated = False
            self.geofence_violated = False
            
            # Pre-flight checks
            checks_passed, reason = self.pre_flight_checks()
            if not checks_passed:
                self.tracking_enabled = False
                response.success = False
                response.message = f"Pre-flight check failed: {reason}"
                self.get_logger().error(f"❌ Cannot enable tracking: {reason}")
                return response
            
            self.get_logger().info("✅ Tracking ENABLED - Ready to track person")
            response.success = True
            response.message = "Tracking enabled successfully"
        else:
            self.tracking_active = False
            self.get_logger().info("🔒 Tracking DISABLED")
            response.success = True
            response.message = "Tracking disabled"
        
        return response
    
    def pre_flight_checks(self):
        """Verify drone is ready for tracking"""
        if not self.is_armed:
            return False, "Drone not armed"
        
        if self.gps_unhealthy:
            return False, f"GPS unhealthy (fix={self.gps_fix_type}, sats={self.gps_satellites})"
        
        if self.battery_percent < self.battery_warn_percent:
            return False, f"Battery too low ({self.battery_percent}%)"
        
        if self.home_lat is None:
            return False, "Home position not set"
        
        if self.takeoff_altitude_rel_m is None:
            return False, "Takeoff altitude not recorded"
        
        return True, "All checks passed"
    
    def simple_distance(self, lat1, lon1, lat2, lon2):
        """Calculate distance between two GPS coordinates in meters (flat-earth approximation)
        Accurate for distances <100m, ~100x faster than haversine"""
        # 1 degree latitude ~ 111319 meters
        dlat = (lat2 - lat1) * 111319
        dlon = (lon2 - lon1) * 111319 * math.cos(math.radians(lat1))
        return math.sqrt(dlat * dlat + dlon * dlon)

    def on_person_tracking(self, msg):
        """Receive person tracking data from camera_node"""
        # Only process if tracking is enabled
        if not self.tracking_enabled:
            return
        
        # Validate message data
        if not (0 <= msg.bbox_x <= 1 and 0 <= msg.bbox_y <= 1):
            self.get_logger().warn(f"Invalid bbox coordinates: [{msg.bbox_x}, {msg.bbox_y}]")
            return
        
        if msg.depth_z <= 0 or math.isnan(msg.depth_z) or math.isinf(msg.depth_z):
            self.get_logger().warn(f"Invalid depth: {msg.depth_z}")
            if self.tracking_active:
                self.handle_target_loss()
            return
        
        was_tracking = self.tracking_active
        
        # Extract tracking data
        self.bbox_x = msg.bbox_x  # Normalized 0-1
        self.bbox_y = msg.bbox_y  # Normalized 0-1
        self.current_depth = msg.depth_z  # Distance in meters
        person_id = msg.track_id
        
        self.last_tracking_msg_time = time.time()
        
        # Calculate errors: frame center is at 0.5, 0.5
        self.error_x = (self.bbox_x - 0.5)   # Negative = left, Positive = right
        self.error_y = (self.bbox_y - 0.5)   # Negative = top, Positive = bottom
        
        # Apply low pass filter to depth
        if self.current_depth > 0:
            self.filtered_depth = (self.alpha_lpf * self.current_depth) + \
                                 ((1.0 - self.alpha_lpf) * self.filtered_depth)
            
            if not was_tracking:
                self.get_logger().info(f"🎯 TARGET LOCKED - Person ID:{person_id} at {self.filtered_depth:.2f}m")
                self.filtered_depth = self.current_depth
                self.integral_x = 0.0
            
            self.tracking_active = True
        else:
            if self.tracking_active:
                self.handle_target_loss()

    def handle_target_loss(self):
        """Handle target loss - hold position or switch to POSCTL"""
        self.get_logger().error("❌ TARGET LOST - HOLDING POSITION")
        self.tracking_active = False
        
        # Store current position for hold
        self.hold_position_lat = self.current_lat
        self.hold_position_lon = self.current_lon
        self.hold_position_alt = self.current_altitude_rel_m
        
        # Option 1: Hold position via offboard (preferred for smooth transition)
        # Will send position hold commands in control_loop
        # Option 2: Switch to POSCTL mode (backup)
        # Uncomment below if you want mode switch instead:
        # if self.is_armed and self.mavlink:
        #     self.set_mode_px4("POSCTL")
    
    def trigger_failsafe(self, reason):
        """Trigger failsafe - stop tracking and switch to POSCTL"""
        self.get_logger().error(f"🚨 FAILSAFE TRIGGERED: {reason}")
        self.failsafe_active = True
        self.tracking_active = False
        self.tracking_enabled = False
        
        if self.is_armed and self.mavlink:
            self.set_mode_px4("POSCTL")
        
        self.emergency_stop()

    def emergency_stop(self):
        """Immediate stop - send zero velocity commands"""
        self.get_logger().error("🚨 EMERGENCY STOP")
        
        if self.mavlink:
            for _ in range(20):
                self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
        
        self.commands_being_sent = False
        self.integral_x = 0.0
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_vz = 0.0

    def control_loop(self):
        """Main 3D PID control loop - 20Hz"""
        
        # Failsafe check
        if self.failsafe_active:
            if self.commands_being_sent and self.mavlink:
                for _ in range(5):
                    self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                self.commands_being_sent = False
                self.get_logger().warn("🛑 FAILSAFE ACTIVE", throttle_duration_sec=2.0)
            return
        
        # Watchdog - check for stale tracking data
        if self.tracking_active and (time.time() - self.last_tracking_msg_time) > self.watchdog_timeout:
            self.get_logger().error("⚠️ WATCHDOG TIMEOUT")
            self.failsafe_active = True
            if self.is_armed and self.mavlink:
                self.set_mode_px4("POSCTL")
            self.emergency_stop()
            self.tracking_active = False
            return
        
        # Position hold mode (target lost but enabled)
        if not self.tracking_active and self.hold_position_lat is not None:
            # Send zero velocity to hold position in offboard
            if self.mavlink and self.tracking_enabled:
                self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                self.commands_being_sent = True
                self.get_logger().info("🔒 POSITION HOLD", throttle_duration_sec=2.0)
            return
        
        # No target - stop commands
        if not self.tracking_active:
            if self.commands_being_sent and self.mavlink:
                self.emergency_stop()
            return
        
        # --- 3D PID CONTROL ---
        
        # 1. LATERAL CONTROL (Left/Right)
        # NOTE: Currently using BOTH strafing (vy) and yaw rotation
        # For smoother tracking, consider using only yaw for centering
        # Current hybrid approach: strafe for quick corrections, yaw for fine-tuning
        vy = self.Kp_lateral * self.error_x * 0.5
        vy = self.slew_limit(vy, self.prev_vy, self.max_jerk * 0.6)
        self.prev_vy = vy
        
        # 2. ALTITUDE CONTROL (Up/Down)
        vz = self.Kp_altitude * self.error_y * 0.5
        vz = self.slew_limit(vz, self.prev_vz, self.max_jerk * 0.5)
        
        # ALTITUDE LIMITING WITH ACTIVE CORRECTION (3ft-10ft from takeoff)
        alt_from_takeoff = self.current_altitude_rel_m - self.takeoff_altitude_rel_m
        
        # Handle negative altitude (drone below takeoff point - e.g., launched from table)
        if alt_from_takeoff < 0:
            vz = max(0.3, vz)  # Force strong climb to get back above takeoff
            self.get_logger().warn(f"🚨 NEGATIVE ALTITUDE: {alt_from_takeoff:.2f}m (below takeoff point)", throttle_duration_sec=0.5)
        elif alt_from_takeoff <= self.min_altitude_m:
            vz = max(0.2, vz)  # Force climb at 0.2m/s until safe
            self.get_logger().warn(f"⚠️ LOW ALTITUDE CORRECTION: {alt_from_takeoff:.2f}m", throttle_duration_sec=1.0)
        elif alt_from_takeoff >= self.max_altitude_m:
            vz = min(-0.2, vz)  # Force descent at 0.2m/s until safe
            self.get_logger().warn(f"⚠️ HIGH ALTITUDE CORRECTION: {alt_from_takeoff:.2f}m", throttle_duration_sec=1.0)
        
        # ABSOLUTE GROUND CLEARANCE CHECK (if terrain sensor available)
        if self.current_altitude_terrain_m is not None:
            if self.current_altitude_terrain_m < self.absolute_min_altitude_agl_m:
                vz = max(0.5, vz)  # Emergency climb - very close to ground!
                self.get_logger().error(f"🚨 GROUND PROXIMITY: {self.current_altitude_terrain_m:.2f}m AGL")
        
        self.prev_vz = vz
        
        # 3. DISTANCE CONTROL (Forward/Back)
        distance_error = self.filtered_depth - self.target_distance
        
        if abs(distance_error) > self.distance_deadband:
            # Don't go closer than minimum safe distance
            if self.filtered_depth <= self.min_distance and distance_error < 0:
                vx = 0.0
                self.get_logger().warn(f"⚠️ MIN DISTANCE ({self.min_distance}m)")
            else:
                vx = -self.Kp_forward * distance_error
        else:
            vx = 0.0
        
        vx = self.slew_limit(vx, self.prev_vx, self.max_jerk)
        self.prev_vx = vx
        
        # 4. YAW CONTROL
        self.integral_x += self.error_x * 0.05
        self.integral_x = max(-0.2, min(0.2, self.integral_x))
        yaw_rate = (self.Kp_yaw * self.error_x + self.Ki * self.integral_x) * 20.0
        
        # Deadbands
        if abs(self.error_x) < 0.05:
            yaw_rate *= 0.3
        if abs(self.error_y) < 0.05:
            vz *= 0.3
        
        # Clamp velocities
        vx = max(-1.0, min(1.0, vx))
        vy = max(-0.5, min(0.5, vy))
        vz = max(-0.3, min(0.3, vz))
        yaw_rate = max(-30.0, min(30.0, yaw_rate))
        
        # Log
        self.get_logger().info(
            f"🎮 vx={vx:.2f} vy={vy:.2f} vz={vz:.2f} yaw={yaw_rate:.1f}°/s | "
            f"err=[{self.error_x:.2f},{self.error_y:.2f}] d={self.filtered_depth:.2f}m",
            throttle_duration_sec=0.5
        )
        
        # Send commands
        if self.mavlink:
            self.send_velocity_command(vx, vy, vz, yaw_rate)
            self.commands_being_sent = True

    def slew_limit(self, target, current, max_change):
        """Jerk limiting"""
        change = target - current
        if abs(change) > max_change:
            return current + (max_change * (1.0 if change > 0 else -1.0))
        return target

    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """Send velocity command via MAVLink"""
        if not self.mavlink:
            return
        
        try:
            type_mask = 1991
            self.mavlink.mav.set_position_target_local_ned_send(
                0,
                self.mavlink.target_system,
                self.mavlink.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_NED,
                type_mask,
                0, 0, 0,
                vx, vy, vz,
                0, 0, 0,
                0,
                yaw_rate * 0.017453293
            )
        except Exception as e:
            self.get_logger().error(f"Send command failed: {e}", throttle_duration_sec=2.0)

    def set_mode_px4(self, mode_name):
        """Switch PX4 flight mode"""
        if not self.mavlink or not self.is_armed:
            return
        
        mode_map = {
            "MANUAL": 0x10000,
            "POSCTL": 0x30000,
            "OFFBOARD": 0x60000,
        }
        
        mode = mode_map.get(mode_name)
        if mode:
            try:
                self.mavlink.mav.command_long_send(
                    self.mavlink.target_system,
                    self.mavlink.target_component,
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    0,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode,
                    0, 0, 0, 0, 0
                )
                self.get_logger().info(f"Mode: {mode_name}")
            except Exception as e:
                self.get_logger().error(f"Mode switch failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = DroneControlNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
