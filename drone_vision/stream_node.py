#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import depthai as dai
import gi

gi.require_version('Gst', '1.0')
from gi.repository import Gst

class StreamNode(Node):
    def __init__(self):
        super().__init__('stream_node')
        
        # --- CONFIGURATION ---
        self.pc_ip = "192.168.1.184"
        self.udp_port = 5600
        # ---------------------

        # Publisher for preview frames (for tracker node)
        self.preview_pub = self.create_publisher(Image, '/camera/preview', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        self.bridge = CvBridge()

        self.pipeline = dai.Pipeline()

        # 1. Camera (V3 API)
        cam_rgb = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        
        # 2. Stereo Depth (V3 API)
        monoLeft = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        monoRight = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        
        # Configure stereo
        stereo.setRectification(True)
        stereo.setLeftRightCheck(True)
        stereo.setExtendedDisparity(False)
        stereo.setSubpixel(False)
        
        # Request outputs
        preview_output = cam_rgb.requestOutput((300, 300), type=dai.ImgFrame.Type.RGB888p)
        video_output = cam_rgb.requestOutput((1920, 1080), type=dai.ImgFrame.Type.NV12)
        
        # Link stereo cameras
        monoLeftOut = monoLeft.requestOutput((640, 400), type=dai.ImgFrame.Type.GRAY8)
        monoRightOut = monoRight.requestOutput((640, 400), type=dai.ImgFrame.Type.GRAY8)
        monoLeftOut.link(stereo.left)
        monoRightOut.link(stereo.right)

        # 3. Encoder (FPV Stream)
        video_enc = self.pipeline.create(dai.node.VideoEncoder)
        video_enc.setDefaultProfilePreset(30, dai.VideoEncoderProperties.Profile.H264_BASELINE)
        video_enc.setBitrate(2000 * 1000)
        video_enc.setKeyframeFrequency(30)
        video_enc.setNumBFrames(0)
        video_output.link(video_enc.input)

        # 4. Create output queues
        self.q_h264 = video_enc.bitstream.createOutputQueue(maxSize=1, blocking=False)
        self.q_preview = preview_output.createOutputQueue(maxSize=1, blocking=False)
        self.q_depth = stereo.depth.createOutputQueue(maxSize=1, blocking=False)
        
        # 4. Start Pipeline
        self.pipeline.start()
        
        self.get_logger().info("Stream Pipeline Started!")

        # 5. GStreamer for UDP streaming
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

        # Timer for main loop
        self.timer = self.create_timer(0.005, self.loop)  # 200Hz for minimal latency

    def loop(self):
        if not self.pipeline.isRunning(): 
            return

        # A. Stream H.264 video to QGC
        while self.q_h264.has():
            data = self.q_h264.get().getData()
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit("push-buffer", buf)
        
        # B. Publish preview frames for tracker node
        if self.q_preview.has():
            preview_frame = self.q_preview.get()
            frame = preview_frame.getCvFrame()
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="rgb8")
            self.preview_pub.publish(msg)
        
        # C. Publish depth frames for tracker node
        if self.q_depth.has():
            depth_frame = self.q_depth.get()
            depth_data = depth_frame.getFrame()
            # Depth is in millimeters, convert to float32 for consistency
            depth_msg = self.bridge.cv2_to_imgmsg(depth_data.astype('float32'), encoding="32FC1")
            self.depth_pub.publish(depth_msg)

def main(args=None):
    rclpy.init(args=args)
    node = StreamNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
