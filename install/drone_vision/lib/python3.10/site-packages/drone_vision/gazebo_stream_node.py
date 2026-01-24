#!/usr/bin/env python3
"""
Gazebo Stream Node - Simulation Alternative to Hardware stream_node.py

Subscribes to Gazebo camera topics and streams to QGroundControl via UDP
Maintains 1920x1080 output resolution like hardware version
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import gi
import numpy as np

gi.require_version('Gst', '1.0')
from gi.repository import Gst

class GazeboStreamNode(Node):
    def __init__(self):
        super().__init__('gazebo_stream_node')
        
        # --- CONFIGURATION ---
        self.pc_ip = "127.0.0.1"
        self.udp_port = 5600
        self.stream_width = 1920
        self.stream_height = 1080
        # ---------------------

        # Publishers for downstream nodes (tracker)
        self.preview_pub = self.create_publisher(Image, '/camera/preview', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        
        # Subscribers from Gazebo (note: Gazebo publishes with underscores in topic names)
        self.rgb_sub = self.create_subscription(
            Image, '/oak_d_rgb/image_raw', self.on_rgb_frame, 10
        )
        self.depth_sub = self.create_subscription(
            Image, '/oak_d/depth/image_raw', self.on_depth_frame, 10
        )
        
        self.bridge = CvBridge()
        self.get_logger().info("Gazebo Stream Node Started!")

        # GStreamer for UDP streaming to QGC
        Gst.init(None)
        cmd = (
            f"appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME "
            f"caps=video/x-raw,format=BGR,width={self.stream_width},height={self.stream_height},framerate=30/1 ! "
            f"videoconvert ! "
            f"x264enc tune=zerolatency bitrate=2000 speed-preset=superfast ! "
            f"video/x-h264,stream-format=byte-stream,alignment=au ! "
            f"h264parse ! "
            f"rtph264pay config-interval=1 pt=96 ! "
            f"udpsink host={self.pc_ip} port={self.udp_port} sync=false async=false"
        )
        self.pipeline_gst = Gst.parse_launch(cmd)
        self.appsrc = self.pipeline_gst.get_by_name('source')
        self.pipeline_gst.set_state(Gst.State.PLAYING)
        
        self.get_logger().info(f"✅ Streaming to {self.pc_ip}:{self.udp_port} at {self.stream_width}x{self.stream_height}")

    def on_rgb_frame(self, msg):
        """Receive RGB frame from Gazebo camera"""
        try:
            # Convert to OpenCV format
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Gazebo gives us 1280x800, we need to resize to 1920x1080 for QGC
            # Scale up to match hardware stream resolution
            frame_resized = cv2.resize(frame, (self.stream_width, self.stream_height), 
                                      interpolation=cv2.INTER_LINEAR)
            
            # Send to GStreamer for H264 encoding and UDP streaming
            data = frame_resized.tobytes()
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            buf.pts = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            buf.dts = buf.pts
            buf.duration = 33333333  # ~30 FPS
            self.appsrc.emit('push-buffer', buf)
            
            # Also publish a preview version (300x300) for tracker
            preview = cv2.resize(frame, (300, 300), interpolation=cv2.INTER_LINEAR)
            preview_msg = self.bridge.cv2_to_imgmsg(preview, encoding='bgr8')
            preview_msg.header = msg.header
            self.preview_pub.publish(preview_msg)
            
        except Exception as e:
            self.get_logger().error(f"RGB frame processing error: {e}")

    def on_depth_frame(self, msg):
        """Receive depth frame from Gazebo and republish to tracker"""
        try:
            # Simply republish to /camera/depth/image_rect_raw for tracker_node
            depth_msg = Image()
            depth_msg.header = msg.header
            depth_msg.height = msg.height
            depth_msg.width = msg.width
            depth_msg.encoding = msg.encoding
            depth_msg.is_bigendian = msg.is_bigendian
            depth_msg.step = msg.step
            depth_msg.data = msg.data
            
            self.depth_pub.publish(depth_msg)
            
        except Exception as e:
            self.get_logger().error(f"Depth frame processing error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = GazeboStreamNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
