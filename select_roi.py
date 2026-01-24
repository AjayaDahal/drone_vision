#!/usr/bin/env python3
"""
Manual ROI selector - click and drag on camera preview to select target
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np

class ManualROISelector(Node):
    def __init__(self):
        super().__init__('manual_roi_selector')
        
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/camera/preview',
            self.image_callback,
            10)
        
        self.roi_pub = self.create_publisher(
            Float32MultiArray,
            '/vision/tracking_bbox',
            10)
        
        self.image = None
        self.roi_start = None
        self.roi_end = None
        
        cv2.namedWindow('Select Target ROI')
        cv2.setMouseCallback('Select Target ROI', self.mouse_callback)
        
        self.get_logger().info('Manual ROI Selector started')
        self.get_logger().info('Click and drag on image to select target')
        self.get_logger().info('Press SPACE to confirm, ESC to cancel')
        
    def image_callback(self, msg):
        self.image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        
        if self.image is not None:
            display = self.image.copy()
            
            # Draw current ROI
            if self.roi_start and self.roi_end:
                cv2.rectangle(display, self.roi_start, self.roi_end, (0, 255, 0), 2)
            
            cv2.imshow('Select Target ROI', display)
            key = cv2.waitKey(1)
            
            if key == 32:  # SPACE
                if self.roi_start and self.roi_end:
                    self.publish_roi()
            elif key == 27:  # ESC
                self.roi_start = None
                self.roi_end = None
    
    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.roi_start = (x, y)
            self.roi_end = None
        elif event == cv2.EVENT_MOUSEMOVE:
            if self.roi_start:
                self.roi_end = (x, y)
        elif event == cv2.EVENT_LBUTTONUP:
            if self.roi_start:
                self.roi_end = (x, y)
    
    def publish_roi(self):
        if not self.roi_start or not self.roi_end:
            return
        
        x1 = min(self.roi_start[0], self.roi_end[0])
        y1 = min(self.roi_start[1], self.roi_end[1])
        x2 = max(self.roi_start[0], self.roi_end[0])
        y2 = max(self.roi_start[1], self.roi_end[1])
        
        msg = Float32MultiArray()
        msg.data = [float(x1), float(y1), float(x2), float(y2)]
        
        self.roi_pub.publish(msg)
        self.get_logger().info(f'Published ROI: [{x1}, {y1}, {x2}, {y2}]')

def main(args=None):
    rclpy.init(args=args)
    selector = ManualROISelector()
    
    try:
        rclpy.spin(selector)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
