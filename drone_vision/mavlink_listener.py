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
        
        # ---------------------------------------------------------
        # CONFIGURATION
        # ---------------------------------------------------------
        self.connection_string = 'udpin:0.0.0.0:14560'
        
        # Camera Index: 0 is usually the default USB/CSI camera.
        # If you are using a GStreamer pipeline, put the string here.
        self.video_source = 0 
        # ---------------------------------------------------------

        self.publisher_ = self.create_publisher(Point, '/vision/tracking_target', 10)
        self.bbox_publisher_ = self.create_publisher(Float32MultiArray, '/vision/tracking_bbox', 10)
        
        self.get_logger().info(f"Connecting to MAVLink: {self.connection_string}")
        
        self.get_logger().info(f"Connecting to MAVLink: {self.connection_string}")
        try:
            self.mav_connection = mavutil.mavlink_connection(self.connection_string)
        except Exception as e:
            self.get_logger().error(f"MAVLink Connection Failed: {e}")
            return

        # Initialize Camera for Debugging
        self.cap = cv2.VideoCapture(self.video_source)
        if not self.cap.isOpened():
            self.get_logger().warn(f"⚠️ CAMERA ERROR: Could not open video source {self.video_source}. Debug images will be blank.")
        else:
            self.get_logger().info(f"✅ Camera initialized for debug snapshots.")

        # Start Listener Thread
        self.receiver_thread = threading.Thread(target=self.mavlink_receiver_loop, daemon=True)
        self.receiver_thread.start()

    def mavlink_receiver_loop(self):
        self.get_logger().info("Waiting for ROI packets...")
        self.get_logger().info("Listening on udpin:0.0.0.0:14560 for DEBUG_FLOAT_ARRAY messages...")
        
        while rclpy.ok():
            try:
                # Wait for DEBUG_FLOAT_ARRAY
                msg = self.mav_connection.recv_match(type='DEBUG_FLOAT_ARRAY', blocking=True, timeout=1.0)
                if msg is None: 
                    continue

                # Check for "TARGET" message name
                # Handle bytes vs string decoding safely
                msg_name = msg.name
                if isinstance(msg_name, bytes):
                    msg_name = msg_name.decode('utf-8', errors='ignore')
                msg_name = msg_name.strip('\x00')
                
                self.get_logger().info(f"📦 Received DEBUG_FLOAT_ARRAY - Name: '{msg_name}' | Data: {msg.data[:4]}")

                if msg_name == "TARGET":
                    # 1. Extract Normalized Data
                    # Expecting [x, y, w, h] in 0.0 to 1.0 format
                    norm_x = msg.data[0]
                    norm_y = msg.data[1]
                    norm_w = msg.data[2]
                    norm_h = msg.data[3]

                    self.get_logger().info(f"RECV: Norm[x={norm_x:.2f}, y={norm_y:.2f}, w={norm_w:.2f}, h={norm_h:.2f}]")

                    # 2. CAPTURE & DRAW (The Debug Step)
                    if self.cap.isOpened():
                        ret, frame = self.cap.read()
                        if ret:
                            img_h, img_w, _ = frame.shape
                            
                            # --- MATH: Normalize -> Pixels ---
                            # Assuming x/y is TOP-LEFT corner
                            px = int(norm_x * img_w)
                            py = int(norm_y * img_h)
                            pw = int(norm_w * img_w)
                            ph = int(norm_h * img_h)

                            # Draw Red Box (BGR: 0, 0, 255)
                            # cv2.rectangle(img, start_point, end_point, color, thickness)
                            cv2.rectangle(frame, (px, py), (px + pw, py + ph), (0, 0, 255), 3)
                            
                            # Add Text
                            label = f"ROI: {px},{py} {pw}x{ph}"
                            cv2.putText(frame, label, (px, py - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)

                            # Save to disk
                            timestamp = int(time.time())
                            filename = f"debug_roi_{timestamp}.jpg"
                            cv2.imwrite(filename, frame)
                            self.get_logger().info(f"📸 SNAPSHOT SAVED: {filename}")
                        else:
                            self.get_logger().warn("Failed to capture frame from camera.")

                    # 3. Publish to ROS - Point for backward compat + BBox for tracker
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

    def __del__(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()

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
