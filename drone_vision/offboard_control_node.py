#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from pymavlink import mavutil
import time

class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_node')
        
        # Subscriber for tracking error
        self.tracking_sub = self.create_subscription(
            Point, '/vision/tracking_error', self.on_tracking_error, 10
        )
        
        # MAVLink connection
        self.connection_string = 'udp:127.0.0.1:14550'
        self.get_logger().info(f"Connecting to MAVLink at {self.connection_string}...")
        self.mavlink = mavutil.mavlink_connection(self.connection_string)
        self.mavlink.wait_heartbeat()
        self.get_logger().info("✅ Heartbeat received")
        
        # PID gains
        self.Kp_dist = 0.5   
        self.Kp_alt = 0.8    
        self.Kp_yaw = 1.2    
        
        self.target_distance = 2.5
        
        # State
        self.tracking_active = False
        self.error_x = 0.0  
        self.error_y = 0.0  
        self.current_distance = 0.0  
        
        # Control state - SYNCED WITH DRONE
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.failsafe_triggered = False  # Requires manual mode switch to reset
        self.last_tracking_msg_time = time.time()
        
        # Safety limits
        self.max_velocity = 1.0  
        self.max_yaw_rate = 30.0  
        
        # Timers
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(0.1, self.check_drone_status)
        
        self.get_logger().info("🎮 Offboard Control Ready: Switch Flight Mode to OFFBOARD to activate")
    
    def check_drone_status(self):
        """Monitor actual drone state via MAVLink Heartbeat"""
        msg = self.mavlink.recv_match(type='HEARTBEAT', blocking=False)
        if msg:
            # Check arming state (Base mode bit 7)
            self.is_armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            
            # Detect mode changes to reset failsafe latch
            prev_mode = self.current_mode
            
            # PX4-specific OFFBOARD detection (more robust)
            # PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6 (bits 16-23)
            is_offboard = ((msg.custom_mode >> 16) & 0xFF) == 6
            self.current_mode = "OFFBOARD" if is_offboard else "MANUAL"
            
            # Reset failsafe if user switched OUT of offboard and tracking resumed
            if prev_mode == "OFFBOARD" and self.current_mode != "OFFBOARD":
                if self.failsafe_triggered:
                    self.get_logger().info("🔄 Failsafe reset - ready for re-engagement")
                    self.failsafe_triggered = False
    
    def on_tracking_error(self, msg):
        """Receive tracking error from tracker node"""
        was_tracking = self.tracking_active
        
        self.error_x = msg.x
        self.error_y = msg.y
        self.current_distance = msg.z
        self.last_tracking_msg_time = time.time()
        
        # Logic: If Z is negative, tracker says "I lost it"
        if self.current_distance >= 0:
            self.tracking_active = True
            if not was_tracking:
                self.get_logger().info("✅ Tracking acquired - control active")
        else:
            if self.tracking_active:
                self.get_logger().warn("⚠️  Tracking Lost! Switching to HOLD mode.")
                self.failsafe_land_or_hold()
            self.tracking_active = False
    
    def failsafe_land_or_hold(self):
        """Switch to Position Hold (LOITER) when tracking fails"""
        self.failsafe_triggered = True  # Latch - requires manual reset
        self.set_mode("LOITER")
    
    def control_loop(self):
        """Main control loop - runs at 10Hz"""
        # WATCHDOG: Check for stale tracking data (node crash protection)
        if (time.time() - self.last_tracking_msg_time) > 1.0:  # 1 second timeout
            if self.tracking_active:
                self.get_logger().warn("⚠️  Tracking data stale! Failsafe triggered.")
                self.failsafe_land_or_hold()
                self.tracking_active = False
            return
        
        # SAFETY: If no target, do nothing (Tracker handles the "Lost" signal)
        if not self.tracking_active:
            return
        
        # SAFETY: If failsafe was triggered, require manual mode switch to re-enable
        if self.failsafe_triggered:
            return

        # PID Logic - Calculate velocities based on target
        distance_error = self.current_distance - self.target_distance
        vx = self.Kp_dist * distance_error 
        vz = self.Kp_alt * self.error_y  # Positive error_y (target below center) -> Descend (+vz in NED)
        yaw_rate = self.Kp_yaw * self.error_x * 30.0 
        
        # Clamp
        vx = max(-self.max_velocity, min(self.max_velocity, vx))
        vz = max(-self.max_velocity, min(self.max_velocity, vz))
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, yaw_rate))
        
        # ALWAYS send commands when tracking is active
        # If flight mode is POSCTL/MANUAL, the drone ignores it
        # If flight mode is OFFBOARD, the drone obeys it instantly (zero lag)
        self.send_velocity_command(vx, 0.0, vz, yaw_rate)
    
    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """Send VELOCITY Target (Enables OFFBOARD mode automatically if traffic is sufficient)"""
        # CRITICAL FIX:
        # type_mask = 1991 (0b0000011111000111)
        # Ignore: position (0-2), acceleration (6-8), force (9), YAW ANGLE (10)
        # Use: velocity (3-5), YAW RATE (11)
        
        type_mask = 1991
        
        self.mavlink.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms (not used)
            self.mavlink.target_system,
            self.mavlink.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            type_mask,  # Corrected mask for Velocity + Yaw Rate
            0, 0, 0,  # x, y, z positions (ignored)
            vx, vy, vz,  # x, y, z velocities
            0, 0, 0,  # x, y, z acceleration (ignored)
            0,  # yaw (ignored)
            yaw_rate * 0.017453293  # yaw_rate (rad/s)
        )
    
    def set_mode(self, mode):
        """Helper to switch modes (LOITER, OFFBOARD, etc)"""
        mode_id = self.mavlink.mode_mapping().get(mode)
        if mode_id and self.is_armed:
            self.mavlink.mav.set_mode_send(
                self.mavlink.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )
            self.get_logger().info(f"Commanded mode: {mode}")

def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
