#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from pyueye import ueye
import sys
import gi

gi.require_version('Gst', '1.0')
from gi.repository import Gst, GObject

class HybridCameraNode(Node):
    def __init__(self):
        super().__init__('ueye_hybrid_node')
        
        # --- CONFIGURATION ---
        self.pc_ip = "192.168.1.107"
        self.udp_port = 5600
        # Stream output size (small for fast UDP)
        self.stream_w = 960
        self.stream_h = 540
        # ---------------------

        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        self.mem_ptr = None
        self.mem_id = None
        
        self.get_logger().info("Initializing: 1080p Wide Crop + Auto Exposure...")

        # 1. Setup Camera
        self.h_cam = ueye.HIDS(0)
        ret = ueye.is_InitCamera(self.h_cam, None)
        if ret != ueye.IS_SUCCESS:
            self.get_logger().error(f"Init failed: {ret}")
            sys.exit()
            
        ueye.is_SetColorMode(self.h_cam, ueye.IS_CM_BGR8_PACKED)

        # --- HARDWARE CROP: 1920x1080 ---
        rect_aoi = ueye.IS_RECT()
        ueye.is_AOI(self.h_cam, ueye.IS_AOI_IMAGE_GET_AOI, rect_aoi, ueye.sizeof(rect_aoi))
        sensor_w = rect_aoi.s32Width.value
        sensor_h = rect_aoi.s32Height.value

        target_w, target_h = 1920, 1080
        rect_aoi.s32X = ueye.int((sensor_w - target_w) // 2)
        rect_aoi.s32Y = ueye.int((sensor_h - target_h) // 2)
        rect_aoi.s32Width = ueye.int(target_w)
        rect_aoi.s32Height = ueye.int(target_h)
        ueye.is_AOI(self.h_cam, ueye.IS_AOI_IMAGE_SET_AOI, rect_aoi, ueye.sizeof(rect_aoi))
        
        self.cam_w, self.cam_h = target_w, target_h
        self.get_logger().info(f"Hardware ROI Active: {self.cam_w}x{self.cam_h}")

        # 2. Allocate Memory
        self.mem_ptr = ueye.c_mem_p()
        self.mem_id = ueye.int()
        ueye.is_AllocImageMem(self.h_cam, self.cam_w, self.cam_h, 24, self.mem_ptr, self.mem_id)
        ueye.is_SetImageMem(self.h_cam, self.mem_ptr, self.mem_id)
        
        # 3. Settings & AUTO EXPOSURE
        ueye.is_PixelClock(self.h_cam, ueye.IS_PIXELCLOCK_CMD_SET, ueye.int(86), ueye.sizeof(ueye.int(86)))
        ueye.is_SetFrameRate(self.h_cam, 30.0, ueye.double())
        
        # Enable Auto Shutter & Gain
        ueye.is_SetAutoParameter(self.h_cam, ueye.IS_SET_ENABLE_AUTO_SHUTTER, ueye.double(1), ueye.double(0))
        ueye.is_SetAutoParameter(self.h_cam, ueye.IS_SET_ENABLE_AUTO_GAIN, ueye.double(1), ueye.double(0))

        ueye.is_CaptureVideo(self.h_cam, ueye.IS_WAIT)

        # 4. GStreamer Pipeline
        Gst.init(None)
        cmd = (
            f"appsrc name=source ! video/x-raw,format=BGR,width={self.stream_w},height={self.stream_h},framerate=30/1 ! "
            f"videoconvert ! video/x-raw,format=I420 ! "
            f"x264enc tune=zerolatency bitrate=2000 speed-preset=ultrafast key-int-max=30 ! "
            f"h264parse ! "
            f"rtph264pay config-interval=1 pt=96 ! "
            f"udpsink host={self.pc_ip} port={self.udp_port} sync=false"
        )
        self.pipeline = Gst.parse_launch(cmd)
        self.appsrc = self.pipeline.get_by_name('source')
        self.pipeline.set_state(Gst.State.PLAYING)

        self.timer = self.create_timer(1.0/30.0, self.timer_callback)

    def timer_callback(self):
        if self.mem_ptr:
            # 1. Get 1080p Frame
            array = ueye.get_data(self.mem_ptr, self.cam_w, self.cam_h, 24, self.cam_w * 3, copy=True)
            frame = np.reshape(array, (self.cam_h, self.cam_w, 3))

            # 2. Resize to 960x540 for Stream
            small_frame = cv2.resize(frame, (self.stream_w, self.stream_h), interpolation=cv2.INTER_LINEAR)

            # 3. Push to Pipeline
            data = small_frame.tobytes()
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit("push-buffer", buf)

            # 4. Publish to ROS
            msg = self.bridge.cv2_to_imgmsg(small_frame, encoding="bgr8")
            self.publisher_.publish(msg)

    def __del__(self):
        try:
            if self.mem_ptr:
                ueye.is_FreeImageMem(self.h_cam, self.mem_ptr, self.mem_id)
            ueye.is_ExitCamera(self.h_cam)
            self.pipeline.set_state(Gst.State.NULL)
        except:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = HybridCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
