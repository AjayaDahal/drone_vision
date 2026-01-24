#!/usr/bin/env python3
"""
ROI-based Orange Blob Tracker
User draws ROI → that's the target zone
Tracker finds orange blob and calculates error: how far blob is from ROI center
Goal: Move drone to center blob within ROI
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import numpy as np
import time

class ROIBlobTrackerNode(Node):
    def __init__(self):
        super().__init__('roi_blob_tracker')
        
        # Subscriptions
        self.rgb_sub = self.create_subscription(
            Image, '/camera/preview', self.on_rgb_frame, 10
        )
        self.roi_sub = self.create_subscription(
            Float32MultiArray, '/vision/tracking_bbox', self.on_roi_received, 10
        )
        
        # Publishers
        self.tracking_pub = self.create_publisher(Point, '/vision/tracking_error', 10)
        
        # State
        self.bridge = CvBridge()
        self.current_frame = None
        
        # ROI (target zone) - normalized [x, y, w, h]
        self.roi = None
        self.tracking_active = False
        
        # Orange/Brown color detection (HSV) - WIDE range for Gazebo brown cylinder
        # Brown is orange with low saturation/value
        self.lower_orange_1 = np.array([0, 50, 50])     # Orange-red with low sat/val
        self.upper_orange_1 = np.array([30, 255, 255])  # Bright orange
        
        # Second range for very dark brown (low value)
        self.lower_orange_2 = np.array([0, 30, 20])     # Very dark brown
        self.upper_orange_2 = np.array([30, 150, 150])  # Dark orange/brown
        
        self.min_blob_area = 50  # Very low threshold
        
        # Debug
        self.debug_window_enabled = True
        self.debug_window_name = "ROI Blob Tracker"
        
        # Timer for tracking
        self.tracking_timer = self.create_timer(0.1, self.track_blob)
        
        self.get_logger().info("🎯 ROI Blob Tracker Started - Draw ROI, keep orange inside it")
    
    def on_rgb_frame(self, msg):
        """Receive RGB frame"""
        try:
            self.current_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        except Exception as e:
            self.get_logger().error(f"Frame error: {e}")
    
    def on_roi_received(self, msg):
        """Receive ROI from QGC - this is the TARGET ZONE"""
        if len(msg.data) >= 4:
            self.roi = msg.data[:4]  # [x, y, w, h] normalized
            self.tracking_active = True
            self.get_logger().info(f"📍 ROI Target Zone: [{self.roi[0]:.2f}, {self.roi[1]:.2f}, {self.roi[2]:.2f}, {self.roi[3]:.2f}]")
    
    def track_blob(self):
        """Find orange blob and calculate error from ROI center"""
        if self.current_frame is None or self.roi is None:
            return
        
        frame_h, frame_w = self.current_frame.shape[:2]
        
        # Convert ROI to pixels
        roi_x = int(self.roi[0] * frame_w)
        roi_y = int(self.roi[1] * frame_h)
        roi_w = int(self.roi[2] * frame_w)
        roi_h = int(self.roi[3] * frame_h)
        
        # ROI center (TARGET position)
        roi_center_x = roi_x + roi_w // 2
        roi_center_y = roi_y + roi_h // 2
        
        # Convert to HSV and find orange/brown - TWO RANGES
        hsv = cv2.cvtColor(self.current_frame, cv2.COLOR_RGB2HSV)
        
        # Create two masks and combine them
        mask1 = cv2.inRange(hsv, self.lower_orange_1, self.upper_orange_1)
        mask2 = cv2.inRange(hsv, self.lower_orange_2, self.upper_orange_2)
        mask = cv2.bitwise_or(mask1, mask2)
        
        # Sample HSV values in ROI center for debugging
        roi_center_px = (roi_center_x, roi_center_y)
        if 0 <= roi_center_y < frame_h and 0 <= roi_center_x < frame_w:
            hsv_sample = hsv[roi_center_y, roi_center_x]
            self.get_logger().info(
                f"🎨 ROI center HSV: H={hsv_sample[0]} S={hsv_sample[1]} V={hsv_sample[2]}",
                throttle_duration_sec=2.0
            )
        
        # Clean mask - LIGHTER cleaning to preserve small blobs
        kernel = np.ones((3, 3), np.uint8)  # Smaller kernel
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        
        # Debug: Count total white pixels
        white_pixels = np.count_nonzero(mask)
        self.get_logger().info(
            f"🔍 Mask pixels: {white_pixels} ROI_area: {roi_w*roi_h}",
            throttle_duration_sec=1.0
        )
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if len(contours) == 0:
            self.get_logger().warn("❌ No orange blob detected", throttle_duration_sec=2.0)
            self.publish_lost_signal()
            return
        
        # Find largest blob
        largest_contour = max(contours, key=cv2.contourArea)
        blob_area = cv2.contourArea(largest_contour)
        
        if blob_area < self.min_blob_area:
            self.get_logger().warn(f"⚠️ Blob too small: {blob_area:.0f}", throttle_duration_sec=2.0)
            self.publish_lost_signal()
            return
        
        # Get blob bounding box
        blob_x, blob_y, blob_w, blob_h = cv2.boundingRect(largest_contour)
        blob_center_x = blob_x + blob_w // 2
        blob_center_y = blob_y + blob_h // 2
        
        # Calculate ERROR: how far is blob from ROI center?
        # Normalized by ROI dimensions
        error_x = (blob_center_x - roi_center_x) / (roi_w / 2) if roi_w > 0 else 0.0
        error_y = (blob_center_y - roi_center_y) / (roi_h / 2) if roi_h > 0 else 0.0
        
        # Calculate distance metric: how much blob fills the ROI
        # If blob is smaller than ROI, it's far. If bigger, it's close.
        blob_to_roi_ratio = (blob_w * blob_h) / (roi_w * roi_h) if (roi_w * roi_h) > 0 else 1.0
        
        # Publish tracking error
        error_msg = Point()
        error_msg.x = float(error_x)
        error_msg.y = float(error_y)
        error_msg.z = float(blob_to_roi_ratio)  # Distance metric
        self.tracking_pub.publish(error_msg)
        
        # Debug visualization
        if self.debug_window_enabled:
            debug_frame = self.current_frame.copy()
            
            # Draw ROI (TARGET ZONE) in GREEN
            cv2.rectangle(debug_frame, (roi_x, roi_y), 
                         (roi_x + roi_w, roi_y + roi_h), (0, 255, 0), 3)
            cv2.putText(debug_frame, "TARGET ZONE", (roi_x, roi_y - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # Draw blob in CYAN
            cv2.rectangle(debug_frame, (blob_x, blob_y),
                         (blob_x + blob_w, blob_y + blob_h), (0, 255, 255), 2)
            
            # Draw ROI center (TARGET) in RED
            cv2.circle(debug_frame, (roi_center_x, roi_center_y), 8, (0, 0, 255), -1)
            
            # Draw blob center in BLUE
            cv2.circle(debug_frame, (blob_center_x, blob_center_y), 8, (255, 0, 0), -1)
            
            # Draw error vector (YELLOW)
            cv2.arrowedLine(debug_frame, (roi_center_x, roi_center_y),
                           (blob_center_x, blob_center_y), (0, 255, 255), 3)
            
            # Info text
            info_text = [
                f"Error X: {error_x:.2f} ({'RIGHT' if error_x > 0 else 'LEFT'})",
                f"Error Y: {error_y:.2f} ({'DOWN' if error_y > 0 else 'UP'})",
                f"Blob/ROI: {blob_to_roi_ratio:.2f}x",
                f"Blob: {blob_w}x{blob_h} Area: {blob_area:.0f}",
                f"ROI: {roi_w}x{roi_h}"
            ]
            
            y_offset = 30
            for i, text in enumerate(info_text):
                cv2.putText(debug_frame, text, (10, y_offset + i * 30),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # Show mask in corner
            mask_colored = cv2.cvtColor(mask, cv2.COLOR_GRAY2RGB)
            mask_small = cv2.resize(mask_colored, (frame_w // 4, frame_h // 4))
            debug_frame[10:10 + frame_h // 4, frame_w - 10 - frame_w // 4:frame_w - 10] = mask_small
            
            # Convert to BGR for display
            debug_frame_bgr = cv2.cvtColor(debug_frame, cv2.COLOR_RGB2BGR)
            cv2.imshow(self.debug_window_name, debug_frame_bgr)
            cv2.waitKey(1)
        
        self.get_logger().info(
            f"🎯 err=[{error_x:.2f},{error_y:.2f}] ratio={blob_to_roi_ratio:.2f}x",
            throttle_duration_sec=0.5
        )
    
    def publish_lost_signal(self):
        """Signal that blob is lost"""
        error_msg = Point()
        error_msg.x = 0.0
        error_msg.y = 0.0
        error_msg.z = -1.0
        self.tracking_pub.publish(error_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ROIBlobTrackerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
