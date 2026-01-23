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
        
        # Subscriptions with synchronization
        self.rgb_sub = message_filters.Subscriber(self, Image, '/camera/preview')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth/image_rect_raw')
        
        # Synchronize RGB and Depth frames
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 
            queue_size=10, 
            slop=0.1  # 100ms tolerance
        )
        self.sync.registerCallback(self.on_synced_frames)
        
        self.bbox_sub = self.create_subscription(Float32MultiArray, '/vision/tracking_bbox', self.on_bbox_received, 10)
        
        # Publishers
        self.tracking_pub = self.create_publisher(Point, '/vision/tracking_error', 10)
        
        # State
        self.bridge = CvBridge()
        self.current_frame = None
        self.current_depth = None
        self.tracking_bbox = None
        self.tracker_initialized = False
        self.cv_tracker = None
        self.initial_bbox_area = 0
        self.tracking_failures = 0
        
        self.get_logger().info("Tracker Node Started - Waiting for synced RGB+Depth frames and bbox...")
    
    def on_synced_frames(self, rgb_msg, depth_msg):
        """Receive synchronized RGB and Depth frames"""
        try:
            self.current_frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
            self.current_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f"Failed to convert frames: {e}")
    
    def on_bbox_received(self, msg):
        """Receive full bounding box from MAVLink [x, y, w, h] normalized 0-1"""
        if len(msg.data) >= 4:
            self.tracking_bbox = msg.data  # [x, y, w, h]
            self.tracker_initialized = False  # Reset to force new init
            
            # DEBUG: Visualize what we received
            if self.current_frame is not None:
                debug_img = self.current_frame.copy()
                h, w = debug_img.shape[:2]
                
                norm_x, norm_y, norm_w, norm_h = msg.data[:4]
                
                # Y-axis transformation (QGC bottom-left to OpenCV top-left)
                norm_y_opencv = 1.0 - norm_y - norm_h
                
                # Convert to pixels
                px = int(norm_x * w)
                py = int(norm_y_opencv * h)
                pw = int(norm_w * w)
                ph = int(norm_h * h)
                
                # Draw the bounding box
                cv2.rectangle(debug_img, (px, py), (px + pw, py + ph), (0, 255, 255), 3)
                cv2.putText(debug_img, f"RECV BBOX: [{norm_x:.2f}, {norm_y:.2f}, {norm_w:.2f}, {norm_h:.2f}]", 
                           (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                
                # Save evidence
                timestamp = int(time.time())
                filename = f"/tmp/bbox_received_{timestamp}.jpg"
                cv2.imwrite(filename, cv2.cvtColor(debug_img, cv2.COLOR_RGB2BGR))
                self.get_logger().info(f"📸 BBOX EVIDENCE: {filename}")
            
            self.get_logger().info(f"Received BBox: [{msg.data[0]:.2f}, {msg.data[1]:.2f}, {msg.data[2]:.2f}, {msg.data[3]:.2f}]")
            
            # Initialize tracker immediately if we have a frame
            self.initialize_tracker()
    
    def initialize_tracker(self):
        """Initialize OpenCV tracker with received bounding box"""
        if self.tracking_bbox is None or self.current_frame is None:
            return
        
        # Unpack normalized coordinates
        norm_x, norm_y, norm_w, norm_h = self.tracking_bbox[:4]
        
        h, w = self.current_frame.shape[:2]
        
        # Y-axis transformation
        norm_y_opencv = 1.0 - norm_y - norm_h
        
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
        
        # Store initial bbox for quality checks
        self.initial_bbox_area = pw * ph
        self.initial_center_x = px + pw // 2
        self.initial_center_y = py + ph // 2
        self.tracking_failures = 0
        
        # DEBUG: Save initialization frame
        debug_img = self.current_frame.copy()
        cv2.rectangle(debug_img, (px, py), (px + pw, py + ph), (0, 255, 0), 3)
        cv2.putText(debug_img, f"FORCED INIT: [{px},{py},{pw},{ph}]", 
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        timestamp = int(time.time())
        filename = f"/tmp/tracker_init_{timestamp}.jpg"
        cv2.imwrite(filename, cv2.cvtColor(debug_img, cv2.COLOR_RGB2BGR))
        self.get_logger().info(f"📸 INIT SAVED: {filename}")
        
        self.tracker_initialized = True
        self.get_logger().info(f"✅ Tracker initialized with forced ROI: [{px}, {py}, {pw}, {ph}]")
        self.tracking_bbox = None  # Clear after use
        
        # Start tracking timer
        if not hasattr(self, 'tracking_timer'):
            self.tracking_timer = self.create_timer(0.1, self.update_tracker)  # 10Hz tracking
    
    def update_tracker(self):
        """Update tracker with current frame"""
        if not self.tracker_initialized or self.cv_tracker is None or self.current_frame is None:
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
            # Extract depth from ROI to validate tracking
            current_distance = 0.0
            depth_valid = False
            
            if self.current_depth is not None:
                try:
                    # Crop depth image to tracking box
                    depth_roi = self.current_depth[y:y+h, x:x+w]
                    
                    # Filter out invalid depth values (0 or NaN)
                    valid_depths = depth_roi[depth_roi > 0]
                    
                    if len(valid_depths) > 0:
                        # Calculate median depth (robust to outliers)
                        depth_mm = float(np.median(valid_depths))
                        
                        # Convert from millimeters to meters
                        current_distance = depth_mm / 1000.0
                        depth_valid = True
                    else:
                        self.get_logger().warn("⚠️ No valid depth in ROI - object likely left frame")
                        tracking_valid = False  # Fail tracking if no depth
                        
                except Exception as e:
                    self.get_logger().error(f"Depth extraction failed: {e}")
                    tracking_valid = False
        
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
            
            # Publish tracking error with distance
            error_msg = Point()
            error_msg.x = float(error_x)
            error_msg.y = float(error_y)
            error_msg.z = current_distance  # Distance in meters
            self.tracking_pub.publish(error_msg)
            
            self.get_logger().info(f"✅ TRACKING: Error=[{error_x:.2f},{error_y:.2f}] Distance={current_distance:.2f}m")
            
        else:
            # Tracking quality failed
            self.tracking_failures += 1
            self.get_logger().warn(f"⚠️ Tracking quality check failed! Failures: {self.tracking_failures}/3")
            
            # After 3 consecutive failures, give up
            if self.tracking_failures >= 3:
                self.get_logger().error("❌ TRACKING LOST! Resetting to manual control.")
                self.tracker_initialized = False
                self.cv_tracker = None
                
                # Publish zero error to signal tracking lost
                error_msg = Point()
                error_msg.x = 0.0
                error_msg.y = 0.0
                error_msg.z = -1.0  # Negative indicates tracking lost
                self.tracking_pub.publish(error_msg)

def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
