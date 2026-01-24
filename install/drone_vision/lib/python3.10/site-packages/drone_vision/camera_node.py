#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import cv2
import depthai as dai
import numpy as np
import gi
import math
import time

gi.require_version('Gst', '1.0')
from gi.repository import Gst

class SmartTrackingNode(Node):
    def __init__(self):
        super().__init__('smart_tracker')
        
        # --- CONFIGURATION ---
        self.pc_ip = "192.168.1.184"
        self.udp_port = 5600
        self.blob_path = "/home/px4-wizard/drone_ws/models/mobilenet-ssd_openvino_2021.4_6shave.blob"
        # ---------------------

        self.target_sub = self.create_subscription(Point, '/vision/tracking_target', self.on_target_click, 10)
        self.bbox_sub = self.create_subscription(Float32MultiArray, '/vision/tracking_bbox', self.on_bbox_received, 10)
        self.tracking_id = None # Who are we following?
        self.current_frame = None  # Store latest frame for debug
        self.tracking_bbox = None  # Store incoming bounding box for forced init
        self.tracker_initialized = False
        self.cv_tracker = None  # OpenCV tracker instance

        self.pipeline = dai.Pipeline()

        # 1. Camera (V3 API - use Camera node with .build() and requestOutput)
        cam_rgb = self.pipeline.create(dai.node.Camera).build()
        
        # Request two outputs: one for NN (300x300) and one for video streaming (1920x1080 for H.264 compatibility)
        preview_output = cam_rgb.requestOutput((300, 300), type=dai.ImgFrame.Type.RGB888p)
        video_output = cam_rgb.requestOutput((1920, 1080), type=dai.ImgFrame.Type.NV12)

        # 2. Neural Network (Object Detection)
        nn = self.pipeline.create(dai.node.DetectionNetwork)
        nn.setConfidenceThreshold(0.5)
        nn.setBlobPath(self.blob_path)
        nn.setNumInferenceThreads(2)
        nn.input.setBlocking(False)
        preview_output.link(nn.input)

        # 3. Encoder (FPV Stream)
        video_enc = self.pipeline.create(dai.node.VideoEncoder)
        video_enc.setDefaultProfilePreset(30, dai.VideoEncoderProperties.Profile.H264_BASELINE)
        video_enc.setBitrate(2000 * 1000)
        video_enc.setKeyframeFrequency(30)
        video_enc.setNumBFrames(0)
        video_output.link(video_enc.input)

        # 4. Create output queues directly from node outputs (V3 style)
        self.q_h264 = video_enc.bitstream.createOutputQueue(maxSize=1, blocking=False)
        self.q_nn = nn.out.createOutputQueue(maxSize=1, blocking=False)
        self.q_preview = preview_output.createOutputQueue(maxSize=1, blocking=False)
        
        # 5. Start Pipeline (V3 API - use pipeline.start() instead of Device)
        self.pipeline.start()
        
        self.get_logger().info("AI Tracking Pipeline Started!")

        # 6. GStreamer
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

        self.timer = self.create_timer(0.01, self.loop)

    def on_bbox_received(self, msg):
        """Receive full bounding box from MAVLink [x, y, w, h] normalized 0-1"""
        if len(msg.data) >= 4:
            self.tracking_bbox = msg.data  # [x, y, w, h]
            self.tracker_initialized = False  # Reset to force new init
            
            # ---------------- DEBUG START: Visualize what we received ----------------
            if self.current_frame is not None:
                debug_img = self.current_frame.copy()
                h, w = debug_img.shape[:2]
                
                norm_x, norm_y, norm_w, norm_h = msg.data[:4]
                
                # Apply SAME Y-axis transformation as tracker init
                norm_y_opencv = 1.0 - norm_y - norm_h
                
                # Convert to pixels
                px = int(norm_x * w)
                py = int(norm_y_opencv * h)
                pw = int(norm_w * w)
                ph = int(norm_h * h)
                
                # Draw the bounding box
                cv2.rectangle(debug_img, (px, py), (px + pw, py + ph), (0, 255, 255), 3)
                
                # Add text
                debug_text = f"RECV BBOX: [{norm_x:.2f}, {norm_y:.2f}, {norm_w:.2f}, {norm_h:.2f}]"
                cv2.putText(debug_img, debug_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 
                           0.6, (0, 255, 255), 2)
                debug_text2 = f"PX: [{px}, {py}, {pw}, {ph}]"
                cv2.putText(debug_img, debug_text2, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 
                           0.6, (0, 255, 255), 2)
                
                # Save evidence
                timestamp = int(time.time())
                filename = f"/tmp/bbox_received_{timestamp}.jpg"
                cv2.imwrite(filename, debug_img)
                self.get_logger().info(f"📸 BBOX EVIDENCE: {filename}")
            # ---------------- DEBUG END ----------------
            
            self.get_logger().info(f"Received BBox: [{msg.data[0]:.2f}, {msg.data[1]:.2f}, {msg.data[2]:.2f}, {msg.data[3]:.2f}]")
    
    def on_target_click(self, msg):
        # User clicked QGC! (Legacy Point message - bbox is better)
        self.get_logger().info(f"Target Request at: {msg.x:.2f}, {msg.y:.2f}")

    def loop(self):
        # Check if pipeline is running (V3 API)
        if not self.pipeline.isRunning(): 
            return

        # A. Capture Preview Frame for Debug
        if self.q_preview.has():
            preview_frame = self.q_preview.get()
            self.current_frame = preview_frame.getCvFrame()
        
        # B. Stream Video
        while self.q_h264.has():
            data = self.q_h264.get().getData()
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit("push-buffer", buf)

        # C. Force Initialize Tracker with User's Bounding Box
        if self.tracking_bbox is not None and not self.tracker_initialized and self.current_frame is not None:
            # Unpack normalized coordinates
            norm_x, norm_y, norm_w, norm_h = self.tracking_bbox[:4]
            
            h, w = self.current_frame.shape[:2]
            
            # Y-AXIS FLIP for QGC compatibility
            # QGC sends (x, y) as TOP-LEFT in QGC coords (0,0 = bottom-left)
            # We need to convert to OpenCV coords (0,0 = top-left)
            # So: opencv_y = (1.0 - qgc_y) BUT we need the TOP of the box
            # QGC box goes from y to y+h downward in QGC space
            # Which is (1-y-h) to (1-y) in OpenCV space
            norm_y_opencv = 1.0 - norm_y - norm_h  # Top of box in OpenCV coords
            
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
            
            # Initialize OpenCV tracker (CSRT is good for accuracy, KCF for speed)
            self.cv_tracker = cv2.TrackerCSRT_create()
            bbox_tuple = (px, py, pw, ph)
            self.cv_tracker.init(self.current_frame, bbox_tuple)
            
            # Store initial bbox for quality checks
            self.initial_bbox_area = pw * ph
            self.tracking_failures = 0
            
            # DEBUG: Save initialization frame
            debug_img = self.current_frame.copy()
            cv2.rectangle(debug_img, (px, py), (px + pw, py + ph), (0, 255, 0), 3)
            cv2.putText(debug_img, f"FORCED INIT: [{px},{py},{pw},{ph}]", 
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            timestamp = int(time.time())
            filename = f"/tmp/tracker_init_{timestamp}.jpg"
            cv2.imwrite(filename, debug_img)
            self.get_logger().info(f"📸 INIT SAVED: {filename}")
            
            self.tracker_initialized = True
            self.tracking_id = "FORCED_TRACKING"
            self.get_logger().info(f"✅ Tracker initialized with forced ROI: [{px}, {py}, {pw}, {ph}]")
            self.tracking_bbox = None  # Clear after use
        
        # D. Update Tracker and Get Results
        if self.tracker_initialized and self.cv_tracker is not None and self.current_frame is not None:
            success, bbox = self.cv_tracker.update(self.current_frame)
            
            # QUALITY CHECKS
            tracking_valid = False
            if success:
                x, y, w, h = [int(v) for v in bbox]
                
                # Check 1: Bbox must be within frame bounds
                if x >= 0 and y >= 0 and x + w <= self.current_frame.shape[1] and y + h <= self.current_frame.shape[0]:
                    
                    # Check 2: Bbox size shouldn't shrink below 20% of original (likely lost)
                    current_area = w * h
                    if current_area >= 0.2 * self.initial_bbox_area:
                        
                        # Check 3: Bbox shouldn't be too small (minimum 10x10 pixels)
                        if w >= 10 and h >= 10:
                            tracking_valid = True
            
            if tracking_valid:
                # Reset failure counter on good tracking
                self.tracking_failures = 0
                
                # Draw tracking box
                if self.current_frame is not None:
                    track_img = self.current_frame.copy()
                    cv2.rectangle(track_img, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.putText(track_img, "TRACKING", (x, y - 10), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                
                # Calculate center (for flight commands)
                center_x = x + w // 2
                center_y = y + h // 2
                
                # Calculate normalized position relative to frame center
                frame_center_x = self.current_frame.shape[1] // 2
                frame_center_y = self.current_frame.shape[0] // 2
                error_x = (center_x - frame_center_x) / frame_center_x  # -1.0 to 1.0
                error_y = (center_y - frame_center_y) / frame_center_y  # -1.0 to 1.0
                
                self.get_logger().info(f"✅ TRACKING: Box=[{x},{y},{w},{h}] Error=[{error_x:.2f},{error_y:.2f}]")
                
                # TODO: Send velocity commands to PX4 based on error_x, error_y
                # error_x: negative = target left, positive = target right
                # error_y: negative = target up, positive = target down
                
            else:
                # Tracking quality failed
                self.tracking_failures += 1
                self.get_logger().warn(f"⚠️ Tracking quality check failed! Failures: {self.tracking_failures}/3")
                
                # After 3 consecutive failures, give up
                if self.tracking_failures >= 3:
                    self.get_logger().error("❌ TRACKING LOST! Resetting to manual control.")
                    self.tracker_initialized = False
                    self.cv_tracker = None
                    self.tracking_id = None
                    
                    # TODO: Send command to PX4 to switch to POSITION mode (manual control)
                    # This would be done via MAVROS or similar:
                    # - Stop sending velocity commands
                    # - Send mode change command to PX4
                    # - Log for operator to take over

def main(args=None):
    rclpy.init(args=args)
    node = SmartTrackingNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()