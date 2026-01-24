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
        # Reduced resolution for smoother streaming
        self.stream_width = 1280
        self.stream_height = 720
        # Preview for tracker (larger for better detection)
        self.preview_width = 640
        self.preview_height = 480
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

        # GStreamer for UDP streaming to QGC - Optimized for low latency
        Gst.init(None)
        cmd = (
            f"appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME "
            f"caps=video/x-raw,format=BGR,width={self.stream_width},height={self.stream_height},framerate=20/1 ! "
            f"videoconvert ! "
            f"x264enc tune=zerolatency bitrate=800 speed-preset=ultrafast key-int-max=20 ! "
            f"video/x-h264,stream-format=byte-stream,alignment=au ! "
            f"h264parse ! "
            f"rtph264pay config-interval=1 pt=96 mtu=1400 ! "
            f"udpsink host={self.pc_ip} port={self.udp_port} sync=false async=false"
        )
        self.pipeline_gst = Gst.parse_launch(cmd)
        self.appsrc = self.pipeline_gst.get_by_name('source')
        self.pipeline_gst.set_state(Gst.State.PLAYING)
        
        # Frame throttling
        self.frame_count = 0
        self.stream_every_n_frames = 1  # Stream every frame (but at 20fps)
        
        self.get_logger().info(f"✅ Streaming to {self.pc_ip}:{self.udp_port} at {self.stream_width}x{self.stream_height} @ 20fps")

    def on_rgb_frame(self, msg):
        """Receive RGB frame from Gazebo camera"""
        try:
            self.frame_count += 1
            
            # Convert to OpenCV format (Gazebo gives 1280x800)
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Resize to streaming resolution (minimal resizing for speed)
            frame_resized = cv2.resize(frame, (self.stream_width, self.stream_height), 
                                      interpolation=cv2.INTER_NEAREST)  # Faster interpolation
            
            # Stream to QGC (throttled)
            if self.frame_count % self.stream_every_n_frames == 0:
                data = frame_resized.tobytes()
                buf = Gst.Buffer.new_allocate(None, len(data), None)
                buf.fill(0, data)
                buf.duration = 50000000  # 20 FPS = 50ms per frame
                
                # Use simple incrementing pts instead of ROS timestamp
                buf.pts = self.frame_count * 50000000
                buf.dts = buf.pts
                
                self.appsrc.emit('push-buffer', buf)
            
            # Publish preview for tracker (larger now for better detection)
            preview = cv2.resize(frame, (self.preview_width, self.preview_height), 
                                interpolation=cv2.INTER_LINEAR)
            
            # Convert BGR to RGB for tracker
            preview_rgb = cv2.cvtColor(preview, cv2.COLOR_BGR2RGB)
            preview_msg = self.bridge.cv2_to_imgmsg(preview_rgb, encoding='rgb8')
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
