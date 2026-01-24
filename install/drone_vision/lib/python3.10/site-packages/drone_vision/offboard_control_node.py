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
        self.connection_string = 'udp:127.0.0.1:14540'
        self.get_logger().info(f"Connecting to MAVLink at {self.connection_string}...")
        self.mavlink = mavutil.mavlink_connection(self.connection_string)
        self.mavlink.wait_heartbeat()
        self.get_logger().info("✅ Heartbeat received")
        
        # PID gains - SIMPLE like HW code
        self.Kp_forward = 0.35  # Moderate approach speed
        self.Kp_alt = 0.0      # DISABLED - maintain altitude
        self.Kp_yaw = 0.8      # Yaw for centering
        
        # Blob-based distance control
        self.target_blob_ratio = 0.85  # Target slightly smaller than initial (stay farther)
        self.blob_tolerance = 0.10     # ±10% tolerance (tighter control)
        self.min_blob_ratio = 0.50     # Safety: Stop if target gets too small (too far away)
        
        # State
        self.tracking_active = False
        self.error_x = 0.0  
        self.error_y = 0.0  
        self.width_ratio = 1.0  # Current width / initial width
        
        # Integral terms for PID (minimal)
        self.integral_x = 0.0
        self.Ki_yaw = 0.01  # Very small integral
        
        # Control state
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.last_tracking_msg_time = 0.0
        self.commands_being_sent = False
        
        # Failsafe latch - once triggered, requires manual reset via mode switch
        self.failsafe_active = False
        self.awaiting_manual_reset = False
        
        # Safety limits
        self.max_velocity = 2.0
        self.max_yaw_rate = 40.0
        
        # Timers
        self.control_timer = self.create_timer(0.05, self.control_loop)  # 20Hz for solid OFFBOARD
        self.status_timer = self.create_timer(0.1, self.check_drone_status)
        
        self.get_logger().info("🎮 Offboard Control Ready - Automatic engagement on target lock")
    
    def check_drone_status(self):
        """Monitor actual drone state via MAVLink Heartbeat"""
        msg = self.mavlink.recv_match(type='HEARTBEAT', blocking=False)
        if msg:
            was_armed = self.is_armed
            self.is_armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            
            prev_mode = self.current_mode
            is_offboard = ((msg.custom_mode >> 16) & 0xFF) == 6
            self.current_mode = "OFFBOARD" if is_offboard else "POSITION"
            
            # CRITICAL: Reset failsafe ONLY if user manually exits OFFBOARD
            if prev_mode == "OFFBOARD" and self.current_mode != "OFFBOARD" and self.awaiting_manual_reset:
                self.get_logger().info("🔄 Manual mode change detected - Failsafe RESET, ready for new target")
                self.failsafe_active = False
                self.awaiting_manual_reset = False
            
            # Log mode changes
            if prev_mode != self.current_mode and prev_mode != "UNKNOWN":
                if self.failsafe_active:
                    self.get_logger().warn(f"🚁 Mode: {prev_mode} → {self.current_mode} [FAILSAFE ACTIVE - No auto re-engage]")
                else:
                    self.get_logger().info(f"🚁 Mode: {prev_mode} → {self.current_mode}")
            
            # Log arming state changes
            if was_armed != self.is_armed:
                if self.is_armed:
                    self.get_logger().info("✅ Drone ARMED")
                else:
                    self.get_logger().warn("⚠️  Drone DISARMED")
    
    def on_tracking_error(self, msg):
        """Receive tracking error from tracker node"""
        was_tracking = self.tracking_active
        
        self.error_x = msg.x
        self.error_y = msg.y
        self.width_ratio = msg.z  # Now receiving width ratio (1.0 = initial width)
        self.last_tracking_msg_time = time.time()
        
        # Logic: If Z is negative, tracker says "I lost it"
        if self.width_ratio >= 0:
            if not was_tracking:
                self.get_logger().info("🎯 TARGET LOCKED - Ready (switch to OFFBOARD to control)")
                # Reset integrators on new lock
                self.integral_x = 0.0
            self.tracking_active = True
        else:
            # CRITICAL: Target lost - IMMEDIATE action
            if self.tracking_active:
                self.get_logger().error("❌❌❌ TARGET LOST - EMERGENCY STOP NOW!")
                # Set failsafe latch
                self.failsafe_active = True
                self.awaiting_manual_reset = True
                # Switch mode IMMEDIATELY (don't wait for emergency_stop function)
                if self.is_armed:
                    self.set_mode_px4("POSCTL")
                # Then call full emergency stop
                self.emergency_stop()
            self.tracking_active = False
    
    def emergency_stop(self):
        """Immediate stop - flood with zero velocity commands"""
        self.get_logger().error("🚨🚨 EMERGENCY STOP - FLOODING ZERO COMMANDS")
        
        # Flood with zero velocity commands (50 times for absolute certainty)
        for i in range(50):
            self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
            if i % 10 == 0:
                time.sleep(0.005)  # Brief pause every 10 commands
        
        self.get_logger().warn("🛑 EMERGENCY STOP COMPLETE")
        self.commands_being_sent = False
        
        # Reset integrator
        self.integral_x = 0.0
    
    def control_loop(self):
        """Main control loop - runs at 10Hz"""
        # CRITICAL: If failsafe is active, do NOT send any commands
        if self.failsafe_active:
            if self.commands_being_sent:
                # Send zeros to ensure full stop
                for _ in range(10):
                    self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                self.commands_being_sent = False
                self.get_logger().warn("🛑 FAILSAFE ACTIVE - Commands stopped. Manual mode switch required.", throttle_duration_sec=5.0)
            return
        
        # WATCHDOG: Check for stale tracking data (VERY tight timeout)
        if self.tracking_active and (time.time() - self.last_tracking_msg_time) > 0.2:
            self.get_logger().error("⚠️⚠️ WATCHDOG: Tracking timeout - EMERGENCY STOP!")
            # Set failsafe latch
            self.failsafe_active = True
            self.awaiting_manual_reset = True
            # Immediate mode switch
            if self.is_armed:
                self.set_mode_px4("POSCTL")
            self.emergency_stop()
            self.tracking_active = False
            return
        
        # If no target, stop sending commands
        if not self.tracking_active:
            if self.commands_being_sent:
                self.emergency_stop()
            return
        
        # Commands will be sent when target is locked (required for OFFBOARD mode entry)
        # But they only take effect once user manually switches to OFFBOARD
        
        # SAFETY CHECK: Target too far away (width too small)
        if self.width_ratio < self.min_blob_ratio:
            self.get_logger().error(
                f"⚠️⚠️ TARGET TOO FAR: width={self.width_ratio:.2f}x < min={self.min_blob_ratio:.2f}x - EMERGENCY STOP"
            )
            # Set failsafe latch
            self.failsafe_active = True
            self.awaiting_manual_reset = True
            # Switch mode immediately
            if self.is_armed:
                self.set_mode_px4("POSCTL")
            self.emergency_stop()
            self.tracking_active = False
            return
        
        # Width-based distance control (WIDTH is more stable than area)
        # If width gets bigger (ratio > 1), back off (negative vx)
        # If width gets smaller (ratio < 1), approach (positive vx)
        width_error = self.width_ratio - self.target_blob_ratio
        
        # Only adjust if outside tolerance zone
        if abs(width_error) > self.blob_tolerance:
            # Asymmetric control: back off 2x faster than approach to avoid overshoot
            if width_error > 0:  # Too close (width bigger than target)
                vx = -self.Kp_forward * 2.0 * width_error  # Back off aggressively
                self.get_logger().info(
                    f"⬅️ BACKING OFF: width={self.width_ratio:.2f}x target={self.target_blob_ratio:.2f}x error={width_error:.2f} vx={vx:.2f}",
                    throttle_duration_sec=0.3
                )
            else:  # Too far (width smaller than target)
                vx = -self.Kp_forward * width_error  # Approach gently
                self.get_logger().info(
                    f"➡️ APPROACHING: width={self.width_ratio:.2f}x target={self.target_blob_ratio:.2f}x error={width_error:.2f} vx={vx:.2f}",
                    throttle_duration_sec=0.3
                )
        else:
            vx = 0.0  # Hold position if width is good
        
        # Yaw control for centering (with small integral)
        self.integral_x += self.error_x * 0.05
        self.integral_x = max(-0.2, min(0.2, self.integral_x))
        yaw_rate = (self.Kp_yaw * self.error_x + self.Ki_yaw * self.integral_x) * 25.0
        
        # Lateral velocity for centering
        vy = self.error_x * 0.25
        
        # NO altitude changes - maintain current height
        vz = 0.0
        
        # Deadband for stability
        if abs(self.error_x) < 0.1:
            yaw_rate *= 0.2
            vy *= 0.2
        
        # Clamp velocities
        vx = max(-1.0, min(1.0, vx))
        vy = max(-0.5, min(0.5, vy))
        yaw_rate = max(-30.0, min(30.0, yaw_rate))
        
        # Log commanding status
        if self.current_mode == "OFFBOARD":
            self.get_logger().info(
                f"🎮 COMMANDING: vx={vx:.2f} vy={vy:.2f} yaw={yaw_rate:.1f} | "
                f"err_x={self.error_x:.2f} width={self.width_ratio:.2f}x",
                throttle_duration_sec=0.5
            )
        else:
            self.get_logger().info(
                f"📡 READY: vx={vx:.2f} vy={vy:.2f} yaw={yaw_rate:.1f} | "
                f"Mode:{self.current_mode} (switch to OFFBOARD to activate)",
                throttle_duration_sec=1.0
            )
        
        # Send commands
        self.send_velocity_command(vx, vy, vz, yaw_rate)
        self.commands_being_sent = True
    
    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """Send VELOCITY Target"""
        type_mask = 1991  # Use velocity (3-5) and yaw rate (11)
        
        self.mavlink.mav.set_position_target_local_ned_send(
            0,
            self.mavlink.target_system,
            self.mavlink.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            type_mask,
            0, 0, 0,  # positions (ignored)
            vx, vy, vz,  # velocities
            0, 0, 0,  # accelerations (ignored)
            0,  # yaw (ignored)
            yaw_rate * 0.017453293  # yaw_rate (rad/s)
        )
    
    def set_mode_px4(self, mode_name):
        """Switch PX4 flight mode"""
        mode_map = {
            "MANUAL": 0x10000,
            "POSCTL": 0x30000,
            "OFFBOARD": 0x60000,
        }
        
        mode = mode_map.get(mode_name)
        if mode and self.is_armed:
            self.mavlink.mav.command_long_send(
                self.mavlink.target_system,
                self.mavlink.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode,
                0, 0, 0, 0, 0
            )
            self.get_logger().info(f"Mode command sent: {mode_name}")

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
