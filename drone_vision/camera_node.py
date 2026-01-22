#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import depthai as dai
import numpy as np
import sys
import gi

gi.require_version('Gst', '1.0')
from gi.repository import Gst, GObject

class OAKDCameraNode(Node):
    def __init__(self):
        super().__init__('oakd_camera_node')
        
        # --- CONFIGURATION ---
        self.pc_ip = "192.168.1.107"   # <--- CONFIRM IP
        self.udp_port = 5600
        # ---------------------

        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        
        self.get_logger().info(f"DepthAI Version: {dai.__version__} (V3 FPV Mode)")

        # --- 1. BUILD THE PIPELINE ---
        self.pipeline = dai.Pipeline()

        # Source: Color Camera
        cam_rgb = self.pipeline.create(dai.node.ColorCamera)
        cam_rgb.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam_rgb.setFps(30)
        cam_rgb.setInterleaved(False)
        cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam_rgb.setPreviewSize(640, 360) 

        # Encoder: H.264 (FPV Tuned)
        video_enc = self.pipeline.create(dai.node.VideoEncoder)
        video_enc.setDefaultProfilePreset(30, dai.VideoEncoderProperties.Profile.H264_BASELINE)
        video_enc.setBitrate(2000 * 1000) # 2 Mbps for low latency
        video_enc.setKeyframeFrequency(30) 
        video_enc.setNumBFrames(0) # Zero B-Frames = Fastest encoding

        # Link
        cam_rgb.video.link(video_enc.input)

        # --- 2. OUTPUT QUEUES (V3 Style) ---
        # We create queues directly from the node outputs.
        # maxSize=1, blocking=False is the key to Low Latency.
        self.q_h264 = video_enc.bitstream.createOutputQueue(maxSize=1, blocking=False)
        self.q_preview = cam_rgb.preview.createOutputQueue(maxSize=1, blocking=False)

        # --- 3. START PIPELINE ---
        # The crash happened here before. In V3, we just start the pipeline.
        # The 'Device' is managed internally.
        self.pipeline.start()
        
        self.get_logger().info("OAK-D Connected & FPV Stream Started!")

        # --- 4. GSTREAMER PIPELINE (Live Tuned) ---
        Gst.init(None)
        cmd = (
            f"appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME ! "
            f"video/x-h264,stream-format=byte-stream,alignment=au ! "
            f"h264parse ! "
            f"rtph264pay config-interval=1 pt=96 ! "
            f"udpsink host={self.pc_ip} port={self.udp_port} sync=false async=false"
        )
        self.pipeline_gst = Gst.parse_launch(cmd)
        self.appsrc = self.pipeline_gst.get_by_name('source')
        self.pipeline_gst.set_state(Gst.State.PLAYING)

        # --- 5. START TIMER ---
        self.timer = self.create_timer(0.005, self.loop_callback)

    def loop_callback(self):
        # In V3, we check if the pipeline is running
        if not self.pipeline.isRunning():
            return

        # A. Handle Video Stream
        while self.q_h264.has():
            pkt = self.q_h264.get()
            data = pkt.getData()
            
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit("push-buffer", buf)

        # B. Handle ROS Preview
        if self.q_preview.has():
            pkt = self.q_preview.get()
            frame = pkt.getCvFrame()
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            self.publisher_.publish(msg)

    def __del__(self):
        try:
            self.pipeline_gst.set_state(Gst.State.NULL)
            # Pipeline cleans itself up in V3
        except:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = OAKDCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()