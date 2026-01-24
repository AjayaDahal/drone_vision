#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import time
import numpy as np
import message_filters

class TrackerNode(Node):
    def __init__(self):
        super().__init__('tracker_node')
        
        # RGB-only subscription (depth not available in Gazebo simulation)
        self.rgb_sub = self.create_subscription(Image, '/camera/preview', self.on_rgb_frame, 10)
        
        self.bbox_sub = self.create_subscription(Float32MultiArray, '/vision/tracking_bbox', self.on_bbox_received, 10)
        
        # Publishers
        self.tracking_pub = self.create_publisher(Point, '/vision/tracking_error', 10)
        
        # State
        self.bridge = CvBridge()
        self.current_frame = None
        self.previous_frame = None
        self.tracking_bbox = None
        self.tracker_initialized = False
        self.cv_tracker = None
        self.initial_bbox_area = 0
        self.tracking_failures = 0
        
        # Detection mode: 'auto' or 'manual'
        self.detection_mode = 'auto'  # Start with auto-detection
        self.auto_detect_enabled = True
        self.last_auto_detect_time = 0.0
        self.auto_detect_interval = 0.5  # Run detection every 0.5s
        
        # Orange cylinder detection parameters (HSV color space)
        # Orange color range in HSV
        self.lower_orange = np.array([5, 100, 100])   # Lower bound for orange
        self.upper_orange = np.array([25, 255, 255])  # Upper bound for orange
        self.min_blob_area = 500  # Minimum area to consider as valid target
        
        # Frame validation
        self.last_frame_time = 0.0
        self.frame_timeout = 0.5  # seconds - if no new frames, assume stream died
        self.frozen_frame_threshold = 0.01  # If frame difference is below this, consider it frozen
        
        # Fixed distance for simulation (no depth sensor)
        self.fixed_distance = 3.0  # meters
        
        # Debug visualization
        self.debug_window_enabled = True
        self.debug_window_name = "Tracker Debug"
        
        self.get_logger().info("Tracker Node Started - AUTO-DETECT mode (orange cylinder) + Manual ROI override")
    
    def on_rgb_frame(self, msg):
        """Receive RGB frame"""
        try:
            new_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            
            # Update frame timestamp
            current_time = time.time()
            self.last_frame_time = current_time
            
            # Store previous frame for frozen detection
            self.previous_frame = self.current_frame
            self.current_frame = new_frame
            
            # If we have a pending manual bbox, use it immediately (override auto)
            if self.tracking_bbox is not None and not self.tracker_initialized:
                self.detection_mode = 'manual'
                self.get_logger().info("📍 Manual ROI received - switching to manual mode")
                self.initialize_tracker()
            
            # Auto-detection disabled - only use manual ROI from QGC
            # elif self.auto_detect_enabled and not self.tracker_initialized:
            #     if (current_time - self.last_auto_detect_time) > self.auto_detect_interval:
            #         self.last_auto_detect_time = current_time
            #         self.auto_detect_target()
                
        except Exception as e:
            self.get_logger().error(f"Failed to convert frame: {e}")
    
    def on_bbox_received(self, msg):
        """Receive full bounding box from MAVLink [x, y, w, h] normalized 0-1 (QGC coordinates)"""
        if len(msg.data) >= 4:
            # Manual ROI override - STOP auto-detection immediately
            self.auto_detect_enabled = False
            self.detection_mode = 'manual'
            
            # Force reset any existing tracker
            self.tracker_initialized = False
            self.cv_tracker = None
            
            # Store coordinates (already in OpenCV format from QGC)
            self.tracking_bbox = msg.data
            
            self.get_logger().info(f"📍 Manual ROI: [{msg.data[0]:.3f}, {msg.data[1]:.3f}, {msg.data[2]:.3f}, {msg.data[3]:.3f}]")
            
            # Initialize tracker immediately if we have a frame
            if self.current_frame is not None:
                self.initialize_tracker()
    
    def initialize_tracker(self):
        """Initialize OpenCV tracker with received bounding box"""
        if self.tracking_bbox is None:
            self.get_logger().warn("❌ INIT FAILED: No tracking_bbox")
            return
            
        if self.current_frame is None:
            self.get_logger().warn("❌ INIT FAILED: No current_frame yet - will retry on next frame")
            return
        
        self.get_logger().info(f"🟢 Initializing tracker with frame shape: {self.current_frame.shape}")
        
        # Unpack normalized coordinates
        norm_x, norm_y, norm_w, norm_h = self.tracking_bbox[:4]
        
        h, w = self.current_frame.shape[:2]
        
        # Y-axis transformation (only for QGC/manual coordinates)
        if self.detection_mode == 'manual':
            # DEBUG: Log what QGC sent
            self.get_logger().info(f"QGC sent: Y={norm_y:.3f} H={norm_h:.3f}")
            
            # TESTING: It seems QGC might already be sending Y from TOP (not bottom)
            # Let's just use it directly without transformation
            norm_y_opencv = norm_y
            
            self.get_logger().info(f"Using Y directly (no transform): Y={norm_y_opencv:.3f}")
        else:
            # Auto-detection already uses OpenCV coordinates
            norm_y_opencv = norm_y
        
        # Convert to pixels
        px = int(norm_x * w)
        py = int(norm_y_opencv * h)
        pw = int(norm_w * w)
        ph = int(norm_h * h)
        
        # Ensure bbox is within frame bounds
        px = max(0, min(px, w - 1))
        py = max(0, min(py, h - 1))
        pw = max(1, min(pw, w - px))
        ph = max(1, min(ph, h - py))
        
        # Initialize OpenCV tracker
        self.cv_tracker = cv2.TrackerCSRT_create()
        bbox_tuple = (px, py, pw, ph)
        self.cv_tracker.init(self.current_frame, bbox_tuple)
        
        # Store initial bbox WIDTH for distance estimation (more stable than area)
        self.initial_bbox_area = pw * ph  # Keep for quality checks
        self.initial_bbox_width = pw      # PRIMARY distance metric
        self.initial_center_x = px + pw // 2
        self.initial_center_y = py + ph // 2
        self.tracking_failures = 0
        
        self.tracker_initialized = True
        self.get_logger().info(f"✅ Tracker initialized with forced ROI: [{px}, {py}, {pw}, {ph}]")
        self.tracking_bbox = None  # Clear after use
        
        # Start tracking timer
        # Check if frames are still being received
        current_time = time.time()
        if (current_time - self.last_frame_time) > self.frame_timeout:
            self.get_logger().error("❌ FRAME TIMEOUT - Camera stream stopped!")
            self.reset_tracker()
            return
        
        # Check if frame is frozen (same as previous frame)
        if self.previous_frame is not None:
            frame_diff = cv2.absdiff(self.current_frame, self.previous_frame)
            mean_diff = np.mean(frame_diff)
            
            if mean_diff < self.frozen_frame_threshold:
                self.get_logger().error(f"❌ FROZEN FRAME DETECTED (diff={mean_diff:.4f}) - Stream stopped!")
                self.reset_tracker()
                return
        
        if not hasattr(self, 'tracking_timer'):
            self.tracking_timer = self.create_timer(0.1, self.update_tracker)  # 10Hz tracking
    
    def update_tracker(self):
        """Update tracker with current frame"""
        if not self.tracker_initialized or self.cv_tracker is None or self.current_frame is None:
            return
        
        # Check if frames are still being received
        current_time = time.time()
        if (current_time - self.last_frame_time) > self.frame_timeout:
            self.get_logger().error("❌ FRAME TIMEOUT - Camera stream stopped!")
            self.reset_tracker()
            return
        
        # Check if frame is frozen (same as previous frame)
        if self.previous_frame is not None:
            frame_diff = cv2.absdiff(self.current_frame, self.previous_frame)
            mean_diff = np.mean(frame_diff)
            
            if mean_diff < self.frozen_frame_threshold:
                self.get_logger().error(f"❌ FROZEN FRAME DETECTED (diff={mean_diff:.4f}) - Stream stopped!")
                self.reset_tracker()
                return
        
        success, bbox = self.cv_tracker.update(self.current_frame)
        
        # QUALITY CHECKS
        tracking_valid = False
        if success:
            x, y, w, h = [int(v) for v in bbox]
            frame_h, frame_w = self.current_frame.shape[:2]
            
            # Calculate current center
            current_center_x = x + w // 2
            current_center_y = y + h // 2
            
            # Check 1: Center must remain within frame bounds
            if (0 <= current_center_x < frame_w and 0 <= current_center_y < frame_h):
                
                # Check 2: Bbox must be substantially within frame bounds (at least 50% visible)
                bbox_left = max(0, x)
                bbox_right = min(frame_w, x + w)
                bbox_top = max(0, y)
                bbox_bottom = min(frame_h, y + h)
                
                visible_width = bbox_right - bbox_left
                visible_height = bbox_bottom - bbox_top
                visible_area = visible_width * visible_height
                full_bbox_area = w * h
                
                if visible_area >= 0.5 * full_bbox_area:  # At least 50% must be visible
                    
                    # Check 3: Bbox size shouldn't shrink below 20% of original
                    if full_bbox_area >= 0.2 * self.initial_bbox_area:
                        
                        # Check 4: Bbox shouldn't be too small (minimum 10x10 pixels)
                        if w >= 10 and h >= 10:
                            tracking_valid = True
        
        if tracking_valid:
            # Use fixed distance for simulation (no depth sensor)
            current_distance = self.fixed_distance
            depth_valid = True
        
        if tracking_valid and depth_valid:
            # Reset failure counter
            self.tracking_failures = 0
            
            # Calculate center
            center_x = x + w // 2
            center_y = y + h // 2
            
            # Calculate normalized error relative to frame center
            frame_center_x = self.current_frame.shape[1] // 2
            frame_center_y = self.current_frame.shape[0] // 2
            error_x = (center_x - frame_center_x) / frame_center_x  # -1.0 to 1.0
            error_y = (center_y - frame_center_y) / frame_center_y  # -1.0 to 1.0
            
            # Calculate WIDTH ratio (current vs initial) - much more stable than area
            current_width = w
            width_ratio = current_width / self.initial_bbox_width if self.initial_bbox_width > 0 else 1.0
            
            # Debug: Log width ratio changes
            self.get_logger().info(
                f"📏 Width: {w}px ratio={width_ratio:.2f}x (initial={self.initial_bbox_width}px)",
                throttle_duration_sec=0.5
            )
            
            # Publish tracking error with width ratio
            error_msg = Point()
            error_msg.x = float(error_x)
            error_msg.y = float(error_y)
            error_msg.z = float(width_ratio)  # Width ratio (1.0 = initial width)
            self.tracking_pub.publish(error_msg)
            
            # Debug visualization
            if self.debug_window_enabled:
                debug_frame = self.current_frame.copy()
                
                # Draw tracking box (GREEN)
                cv2.rectangle(debug_frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                
                # Draw center point (BLUE)
                cv2.circle(debug_frame, (center_x, center_y), 5, (255, 0, 0), -1)
                
                # Draw frame center (RED)
                cv2.circle(debug_frame, (frame_center_x, frame_center_y), 5, (0, 0, 255), -1)
                
                # Draw error vector (YELLOW arrow from center to target)
                cv2.arrowedLine(debug_frame, (frame_center_x, frame_center_y), 
                               (center_x, center_y), (0, 255, 255), 2)
                
                # Draw info text
                info_text = [
                    f"Error X: {error_x:.3f} ({'RIGHT' if error_x > 0 else 'LEFT'})",
                    f"Error Y: {error_y:.3f} ({'DOWN' if error_y > 0 else 'UP'})",
                    f"Width: {width_ratio:.2f}x (initial: {self.initial_bbox_width}px)",
                    f"BBox: {w}x{h}px"
                ]
                
                y_offset = 30
                for i, text in enumerate(info_text):
                    cv2.putText(debug_frame, text, (10, y_offset + i*25), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                
                # Convert RGB to BGR for display
                debug_frame_bgr = cv2.cvtColor(debug_frame, cv2.COLOR_RGB2BGR)
                cv2.imshow(self.debug_window_name, debug_frame_bgr)
                cv2.waitKey(1)
            
            self.get_logger().info(f"✅ TRACKING: Error=[{error_x:.2f},{error_y:.2f}] Width={width_ratio:.2f}x", throttle_duration_sec=0.5)
            
        else:
            # Tracking quality failed
            self.tracking_failures += 1
            self.get_logger().warn(f"⚠️ Tracking quality check failed! Failures: {self.tracking_failures}/1")
            
            # Immediately give up on first failure - safety first!
            if self.tracking_failures >= 1:
                self.get_logger().error("❌ TRACKING LOST! Emergency stop!")
                self.reset_tracker()
    
    def reset_tracker(self):
        """Reset tracker and signal tracking lost"""
        self.tracker_initialized = False
        self.cv_tracker = None
        
        # Re-enable auto-detection if not in manual mode
        if self.detection_mode == 'auto':
            self.auto_detect_enabled = True
            self.get_logger().warn("🔄 Tracker reset - AUTO-DETECT re-enabled")
        else:
            self.get_logger().warn("🔄 Tracker reset - Manual mode (waiting for new ROI)")
        
        # Publish zero error to signal tracking lost
        error_msg = Point()
        error_msg.x = 0.0
        error_msg.y = 0.0
        error_msg.z = -1.0  # Negative indicates tracking lost
        self.tracking_pub.publish(error_msg)
        self.tracking_pub.publish(error_msg)
    
    def initialize_tracker_from_opencv_coords(self):
        """Initialize tracker with coordinates already in OpenCV format (for auto-detection)"""
        if self.tracking_bbox is None or self.current_frame is None:
            return
        
        norm_x, norm_y, norm_w, norm_h = self.tracking_bbox[:4]
        h, w = self.current_frame.shape[:2]
        
        # Already in OpenCV coordinates
        px = int(norm_x * w)
        py = int(norm_y * h)
        pw = int(norm_w * w)
        ph = int(norm_h * h)
        
        # Ensure bbox is within frame bounds
        px = max(0, min(px, w - 1))
        py = max(0, min(py, h - 1))
        pw = max(1, min(pw, w - px))
        ph = max(1, min(ph, h - py))
        
        # Initialize OpenCV tracker
        self.cv_tracker = cv2.TrackerCSRT_create()
        bbox_tuple = (px, py, pw, ph)
        self.cv_tracker.init(self.current_frame, bbox_tuple)
        
        # Store initial bbox WIDTH for distance estimation (more stable than area)
        self.initial_bbox_area = pw * ph  # Keep for quality checks
        self.initial_bbox_width = pw      # PRIMARY distance metric
        self.initial_center_x = px + pw // 2
        self.initial_center_y = py + ph // 2
        self.tracking_failures = 0
        
        self.tracker_initialized = True
        self.get_logger().info(f"✅ Tracker initialized [AUTO]: [{px}, {py}, {pw}, {ph}]")
        self.tracking_bbox = None
        error_msg.y = 0.0
        error_msg.z = -1.0  # Negative indicates tracking lost
        self.tracking_pub.publish(error_msg)
        
        self.get_logger().warn("🔄 Tracker reset - ready for new target")

def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
