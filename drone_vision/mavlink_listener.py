#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray
from pymavlink import mavutil
import threading
import cv2  # OpenCV for visual debugging
import time
import os

class MavlinkDebugNode(Node):
    def __init__(self):
        super().__init__('mavlink_debug_node')
        
        # MAVLink connection for QGC ROI messages
        self.connection_string = 'udpin:0.0.0.0:14560'

        self.publisher_ = self.create_publisher(Point, '/vision/tracking_target', 10)
        self.bbox_publisher_ = self.create_publisher(Float32MultiArray, '/vision/tracking_bbox', 10)
        
        self.get_logger().info(f"Connecting to MAVLink: {self.connection_string}")
        
        self.get_logger().info(f"Connecting to MAVLink: {self.connection_string}")
        try:
            self.mav_connection = mavutil.mavlink_connection(self.connection_string)
        except Exception as e:
            self.get_logger().error(f"MAVLink Connection Failed: {e}")
            return

        # Start Listener Thread
        self.receiver_thread = threading.Thread(target=self.mavlink_receiver_loop, daemon=True)
        self.receiver_thread.start()

    def mavlink_receiver_loop(self):
        self.get_logger().info("Waiting for ROI packets...")
        
        while rclpy.ok():
            try:
                # Wait for DEBUG_FLOAT_ARRAY
                msg = self.mav_connection.recv_match(type='DEBUG_FLOAT_ARRAY', blocking=True, timeout=1.0)
                if msg is None: continue

                # Check for "TARGET" message name
                # Handle bytes vs string decoding safely
                msg_name = msg.name
                if isinstance(msg_name, bytes):
                    msg_name = msg_name.decode('utf-8', errors='ignore')
                msg_name = msg_name.strip('\x00')

                if msg_name == "TARGET":
                    # 1. Extract Normalized Data
                    # Expecting [x, y, w, h] in 0.0 to 1.0 format
                    norm_x = msg.data[0]
                    norm_y = msg.data[1]
                    norm_w = msg.data[2]
                    norm_h = msg.data[3]

                    self.get_logger().info(f"RECV ROI: [{norm_x:.2f}, {norm_y:.2f}, {norm_w:.2f}, {norm_h:.2f}]")

                    # Publish to ROS - Point for backward compat + BBox for tracker
                    point_msg = Point()
                    point_msg.x = float(norm_x)
                    point_msg.y = float(norm_y)
                    point_msg.z = 0.0 
                    self.publisher_.publish(point_msg)
                    
                    # Publish full bounding box [x, y, w, h]
                    bbox_msg = Float32MultiArray()
                    bbox_msg.data = [float(norm_x), float(norm_y), float(norm_w), float(norm_h)]
                    self.bbox_publisher_.publish(bbox_msg)
                    self.get_logger().info(f"Published BBox: [{norm_x:.2f}, {norm_y:.2f}, {norm_w:.2f}, {norm_h:.2f}]")

            except Exception as e:
                self.get_logger().error(f"Loop Error: {e}")
                continue

def main(args=None):
    rclpy.init(args=args)
    node = MavlinkDebugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
