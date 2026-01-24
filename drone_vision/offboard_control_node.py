#!/usr/bin/env python3
"""
Alternative Square Root Controller Implementation
Uses physics-based braking formula: V = sqrt(2*a*d)
More conservative, smoother approach to distance control
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from pymavlink import mavutil
import time
import math

class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_sqrt')
        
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
        
        # --- 3D PID CONTROLLER ---
        # Goal: Keep blob centered in ROI (error = 0)
        # X-axis: Lateral (left/right)
        # Y-axis: Altitude (up/down)
        # Z-axis: Distance (forward/back based on blob size)
        
        self.Kp_lateral = 0.5          # Left/right
        self.Kp_altitude = 0.4         # Up/down
        self.Kp_forward = 1.0          # Forward/back (increased for faster response)
        self.Kp_yaw = 0.8              # Yaw for centering
        
        # Target: blob should fill ~80% of ROI
        self.target_blob_roi_ratio = 0.8
        self.ratio_tolerance = 0.15
        
        # Low Pass Filter
        self.alpha_lpf = 0.3
        self.filtered_ratio = 0.8
        
        # Jerk limiting
        self.max_jerk = 0.15
        
        # State
        self.tracking_active = False
        self.error_x = 0.0  
        self.error_y = 0.0  
        self.blob_roi_ratio = 0.8  # Raw blob/ROI ratio
        
        # Velocity state (for jerk limiting)
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_vz = 0.0
        
        # Integral terms (minimal - mostly proportional)
        self.integral_x = 0.0
        self.Ki_yaw = 0.01
        
        # Control state
        self.is_armed = False
        self.current_mode = "UNKNOWN"
        self.last_tracking_msg_time = 0.0
        self.commands_being_sent = False
        
        # Failsafe latch
        self.failsafe_active = False
        self.awaiting_manual_reset = False
        
        # Timers (20Hz for solid OFFBOARD)
        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.status_timer = self.create_timer(0.1, self.check_drone_status)
        
        self.get_logger().info("🚀 3D PID Controller - ROI-based tracking with X/Y/Z control")

    def check_drone_status(self):
        """Monitor actual drone state via MAVLink Heartbeat"""
        msg = self.mavlink.recv_match(type='HEARTBEAT', blocking=False)
        if msg:
            was_armed = self.is_armed
            self.is_armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            
            prev_mode = self.current_mode
            is_offboard = ((msg.custom_mode >> 16) & 0xFF) == 6
            self.current_mode = "OFFBOARD" if is_offboard else "POSITION"
            
            # Reset failsafe on manual mode change
            if prev_mode == "OFFBOARD" and self.current_mode != "OFFBOARD" and self.awaiting_manual_reset:
                self.get_logger().info("🔄 Manual mode change - Failsafe RESET")
                self.failsafe_active = False
                self.awaiting_manual_reset = False
            
            # Log mode changes
            if prev_mode != self.current_mode and prev_mode != "UNKNOWN":
                status = "[FAILSAFE ACTIVE]" if self.failsafe_active else ""
                self.get_logger().info(f"🚁 Mode: {prev_mode} → {self.current_mode} {status}")
            
            # Log arming changes
            if was_armed != self.is_armed:
                self.get_logger().info(f"{'✅ ARMED' if self.is_armed else '⚠️ DISARMED'}")

    def on_tracking_error(self, msg):
        """Receive tracking error from ROI blob tracker"""
        was_tracking = self.tracking_active
        
        self.error_x = msg.x  # Lateral error
        self.error_y = msg.y  # Vertical error
        self.blob_roi_ratio = msg.z  # Blob size / ROI size
        self.last_tracking_msg_time = time.time()
        
        # Apply Low Pass Filter to ratio
        if self.blob_roi_ratio >= 0:
            if not was_tracking:
                self.get_logger().info("🎯 TARGET LOCKED - 3D tracking active")
                self.filtered_ratio = self.blob_roi_ratio
                self.integral_x = 0.0
            else:
                self.filtered_ratio = (self.alpha_lpf * self.blob_roi_ratio) + \
                                     ((1.0 - self.alpha_lpf) * self.filtered_ratio)
            
            self.tracking_active = True
            
        else:
            # Target lost
            if self.tracking_active:
                self.handle_target_loss()

    def handle_target_loss(self):
        """Handle target loss with failsafe"""
        self.get_logger().error("❌ TARGET LOST - EMERGENCY STOP")
        self.tracking_active = False
        self.failsafe_active = True
        self.awaiting_manual_reset = True
        
        if self.is_armed:
            self.set_mode_px4("POSCTL")
        
        self.emergency_stop()

    def emergency_stop(self):
        """Immediate stop - flood zero commands"""
        self.get_logger().error("🚨 EMERGENCY STOP")
        
        for i in range(50):
            self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
            if i % 10 == 0:
                time.sleep(0.005)
        
        self.commands_being_sent = False
        self.integral_x = 0.0
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_vz = 0.0
        self.get_logger().warn("🛑 STOP COMPLETE")

    def control_loop(self):
        """Main control loop - 3D PID control"""
        # Failsafe check
        if self.failsafe_active:
            if self.commands_being_sent:
                for _ in range(10):
                    self.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                self.commands_being_sent = False
                self.get_logger().warn(
                    "🛑 FAILSAFE - Commands stopped",
                    throttle_duration_sec=5.0
                )
            return
        
        # Watchdog - check for stale data
        if self.tracking_active and (time.time() - self.last_tracking_msg_time) > 0.2:
            self.get_logger().error("⚠️ WATCHDOG TIMEOUT - EMERGENCY STOP")
            self.failsafe_active = True
            self.awaiting_manual_reset = True
            if self.is_armed:
                self.set_mode_px4("POSCTL")
            self.emergency_stop()
            self.tracking_active = False
            return
        
        # No target - stop commands
        if not self.tracking_active:
            if self.commands_being_sent:
                self.emergency_stop()
            return
        
        # --- 3D PID CONTROL ---
        
        # 1. LATERAL (Left/Right) - X axis
        # error_x > 0 means blob is RIGHT → move RIGHT (positive vy)
        vy = self.Kp_lateral * self.error_x
        vy = self.slew_limit(vy, self.prev_vy, self.max_jerk * 0.6)
        self.prev_vy = vy
        
        # 2. ALTITUDE (Up/Down) - Z axis
        # error_y > 0 means blob is DOWN → move DOWN (positive vz)
        vz = self.Kp_altitude * self.error_y
        vz = self.slew_limit(vz, self.prev_vz, self.max_jerk * 0.5)
        self.prev_vz = vz
        
        # 3. DISTANCE (Forward/Back) - based on blob/ROI ratio
        # If blob is small (ratio < target), move forward
        # If blob is large (ratio > target), move back
        ratio_error = self.filtered_ratio - self.target_blob_roi_ratio
        
        if abs(ratio_error) > self.ratio_tolerance:
            if ratio_error > 0:  # Blob too big - back off
                vx = -self.Kp_forward * ratio_error * 1.5
            else:  # Blob too small - approach
                vx = -self.Kp_forward * ratio_error
        else:
            vx = 0.0  # Good distance
        
        vx = self.slew_limit(vx, self.prev_vx, self.max_jerk)
        self.prev_vx = vx
        
        # 4. YAW - Keep blob centered
        self.integral_x += self.error_x * 0.05
        self.integral_x = max(-0.2, min(0.2, self.integral_x))
        yaw_rate = (self.Kp_yaw * self.error_x + self.Ki_yaw * self.integral_x) * 25.0
        
        # Deadband
        if abs(self.error_x) < 0.1:
            yaw_rate *= 0.2
            vy *= 0.2
        if abs(self.error_y) < 0.1:
            vz *= 0.2
        
        # Clamp velocities
        vx = max(-1.5, min(1.5, vx))  # Increased for faster forward/back
        vy = max(-0.7, min(0.7, vy))
        vz = max(-0.5, min(0.5, vz))
        yaw_rate = max(-30.0, min(30.0, yaw_rate))
        
        # Logging
        self.get_logger().info(
            f"🎮 vx={vx:.2f} vy={vy:.2f} vz={vz:.2f} yaw={yaw_rate:.1f} | "
            f"err=[{self.error_x:.2f},{self.error_y:.2f}] ratio={self.filtered_ratio:.2f}x",
            throttle_duration_sec=0.3
        )
        
        # Send commands
        self.send_velocity_command(vx, vy, vz, yaw_rate)
        self.commands_being_sent = True

    def slew_limit(self, target, current, max_change):
        """Jerk limiting - prevents sudden velocity changes"""
        change = target - current
        if abs(change) > max_change:
            return current + (max_change * (1.0 if change > 0 else -1.0))
        return target

    def send_velocity_command(self, vx, vy, vz, yaw_rate):
        """Send velocity command via MAVLink"""
        type_mask = 1991  # Use velocity (bits 3-5) and yaw rate (bit 11)
        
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
            self.get_logger().info(f"Mode switch: {mode_name}")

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
