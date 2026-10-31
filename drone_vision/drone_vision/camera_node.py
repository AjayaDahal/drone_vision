#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray
from drone_vision.msg import PersonTracking
import depthai as dai
import cv2
import time
import math
import gi

gi.require_version('Gst', '1.0')
from gi.repository import Gst

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        
        # Configuration
        self.pc_ip = "192.168.1.207"
        self.udp_port = 5600
        self.confidence_threshold = 0.5
        self.target_class = 0  # Person class in COCO
        self.fullFrameTracking = False
        
        # Tracking state
        self.user_roi = None
        self.tracking_active = False
        self.last_bbox = None  # Store last known bbox to prevent flashing
        self.last_track_id = None
        self.last_depth = None  # Distance in meters
        self.tracking_status = "IDLE"
        self.no_detection_start_time = None
        self.show_message = False
        self.message_text = ""
        
        # Subscribers
        self.bbox_sub = self.create_subscription(
            Float32MultiArray, '/vision/tracking_bbox', self.on_bbox_received, 10)
        
        # Publishers - tracking data for drone control
        self.tracking_pub = self.create_publisher(
            PersonTracking, '/vision/person_tracking', 10)
        
        # Create pipeline
        self.create_pipeline()
        
        # Timer for loop
        self.timer = self.create_timer(0.01, self.loop)  # 100Hz
        
        self.get_logger().info("🚀 Camera Node Started!")
    
    def create_pipeline(self):
        """Create DepthAI pipeline with conditional detection"""
        self.pipeline = dai.Pipeline()
        
        # 1. Cameras
        cam_rgb = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        mono_left = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        mono_right = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        
        # 2. Stereo Depth
        stereo = self.pipeline.create(dai.node.StereoDepth)
        left_output = mono_left.requestOutput((640, 400))
        right_output = mono_right.requestOutput((640, 400))
        left_output.link(stereo.left)
        right_output.link(stereo.right)
        
        # 3. Spatial Detection Network
        spatial_nn = self.pipeline.create(dai.node.SpatialDetectionNetwork).build(cam_rgb, stereo, "yolov6-nano")
        spatial_nn.setConfidenceThreshold(self.confidence_threshold)
        spatial_nn.input.setBlocking(False)
        spatial_nn.setBoundingBoxScaleFactor(0.5)
        spatial_nn.setDepthLowerThreshold(100)
        spatial_nn.setDepthUpperThreshold(5000)
        self.labelMap = spatial_nn.getClasses()
        
        # 4. Object Tracker
        object_tracker = self.pipeline.create(dai.node.ObjectTracker)
        object_tracker.setDetectionLabelsToTrack([self.target_class])
        object_tracker.setTrackerType(dai.TrackerType.SHORT_TERM_IMAGELESS)
        object_tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.SMALLEST_ID)
        
        if self.fullFrameTracking:
            cam_rgb.requestFullResolutionOutput().link(object_tracker.inputTrackerFrame)
            object_tracker.inputTrackerFrame.setBlocking(False)
            object_tracker.inputTrackerFrame.setMaxSize(1)
        else:
            spatial_nn.passthrough.link(object_tracker.inputTrackerFrame)
        
        spatial_nn.passthrough.link(object_tracker.inputDetectionFrame)
        spatial_nn.out.link(object_tracker.inputDetections)
        
        # 5. Video outputs - 720p BGR (stable format)
        preview = cam_rgb.requestOutput((1280, 720), type=dai.ImgFrame.Type.BGR888p)
        
        # 6. Output queues - balanced for stability and low latency
        self.q_tracklets = object_tracker.out.createOutputQueue(maxSize=2, blocking=False)
        self.q_preview = preview.createOutputQueue(maxSize=2, blocking=False)
        
        # 7. Start pipeline
        self.pipeline.start()
        self.get_logger().info("📷 Pipeline started: 1280x720 BGR @ 720p")
        
        # 8. GStreamer pipeline - optimized software encoding (stable)
        Gst.init(None)
        
        self.gst_pipeline = Gst.parse_launch(
            f"appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME "
            f"caps=video/x-raw,format=BGR,width=1280,height=720,framerate=30/1 ! "
            f"queue max-size-buffers=2 leaky=downstream ! "
            f"videoconvert ! "
            f"x264enc tune=zerolatency bitrate=2000 speed-preset=ultrafast key-int-max=15 ! "
            f"video/x-h264,stream-format=byte-stream ! "
            f"h264parse ! "
            f"rtph264pay config-interval=1 pt=96 ! "
            f"udpsink host={self.pc_ip} port={self.udp_port} sync=false async=false"
        )
        self.appsrc = self.gst_pipeline.get_by_name('source')
        self.gst_pipeline.set_state(Gst.State.PLAYING)
        
        self.get_logger().info("📡 Streaming 720p with optimized x264enc (stable mode)")
    
    def on_bbox_received(self, msg):
        """Receive ROI from MAVLink"""
        if len(msg.data) >= 4:
            self.user_roi = list(msg.data[:4])
            self.tracking_active = True
            self.tracking_status = "SEARCHING"
            self.no_detection_start_time = time.time()
            self.show_message = False
            
            self.get_logger().info(f"📍 ROI received: Tracking activated")
    
    def loop(self):
        if not self.pipeline.isRunning():
            return
        
        # Get tracklets (always running, low CPU when not used)
        person_in_roi = False
        track = self.q_tracklets.tryGet()
        if track is not None and isinstance(track, dai.Tracklets) and self.tracking_active:
            for t in track.tracklets:
                if t.status == dai.Tracklet.TrackingStatus.TRACKED and t.label == self.target_class:
                    roi = t.roi
                    person_bbox = [roi.x, roi.y, roi.width, roi.height]
                    
                    if self.user_roi and self.is_bbox_in_roi(person_bbox, self.user_roi):
                        person_in_roi = True
                        # Store for consistent overlay
                        self.last_bbox = person_bbox
                        self.last_track_id = t.id
                        
                        # Calculate true 3D distance (not just Z-depth)
                        spatial = t.spatialCoordinates
                        distance_mm = math.sqrt(spatial.x**2 + spatial.y**2 + spatial.z**2)
                        self.last_depth = distance_mm / 1000.0  # Convert mm to meters
                        
                        self.tracking_status = "TRACKING"
                        self.show_message = False
                        
                        self.get_logger().info(
                            f"🎯 TRACKING ID:{t.id} Distance={self.last_depth:.2f}m (xyz=[{spatial.x:.0f},{spatial.y:.0f},{spatial.z:.0f}]mm)",
                            throttle_duration_sec=1.0
                        )
                        break
        
        # Get preview frame
        preview_frame = self.q_preview.tryGet()
        if preview_frame is not None:
            frame = preview_frame.getCvFrame()
            h, w = frame.shape[:2]
            
            if self.tracking_active:
                # Draw overlay using LAST KNOWN bbox (prevents flashing)
                if self.last_bbox is not None and not self.show_message:
                    x1 = int(self.last_bbox[0] * w)
                    y1 = int(self.last_bbox[1] * h)
                    x2 = int((self.last_bbox[0] + self.last_bbox[2]) * w)
                    y2 = int((self.last_bbox[1] + self.last_bbox[3]) * h)
                    
                    # Blue transparent overlay (80% opacity)
                    overlay = frame.copy()
                    cv2.rectangle(overlay, (x1, y1), (x2, y2), (255, 0, 0), -1)
                    cv2.addWeighted(overlay, 0.8, frame, 0.8, 0, frame)
                    
                    # Draw corner brackets
                    corner_length = 40
                    thickness = 4
                    color = (255, 0, 0)  # Blue
                    
                    # Top-left corner
                    cv2.line(frame, (x1, y1), (x1 + corner_length, y1), color, thickness)
                    cv2.line(frame, (x1, y1), (x1, y1 + corner_length), color, thickness)
                    
                    # Top-right corner
                    cv2.line(frame, (x2, y1), (x2 - corner_length, y1), color, thickness)
                    cv2.line(frame, (x2, y1), (x2, y1 + corner_length), color, thickness)
                    
                    # Bottom-left corner
                    cv2.line(frame, (x1, y2), (x1 + corner_length, y2), color, thickness)
                    cv2.line(frame, (x1, y2), (x1, y2 - corner_length), color, thickness)
                    
                    # Bottom-right corner
                    cv2.line(frame, (x2, y2), (x2 - corner_length, y2), color, thickness)
                    cv2.line(frame, (x2, y2), (x2, y2 - corner_length), color, thickness)
                    
                    # Add text
                    if self.last_track_id is not None:
                        cv2.putText(frame, f"ID:{self.last_track_id}", (x1, y1-10),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                    if self.last_depth is not None:
                        cv2.putText(frame, f"Dist:{self.last_depth:.2f}m", (x1, y1-45),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                
                # Show message if no person detected for 3+ seconds
                if self.show_message:
                    self.draw_message(frame, "No person detected in selected area", (0, 0, 255))
            
            # Stream frame
            data = frame.tobytes()
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit('push-buffer', buf)
        
        # Handle timeout
        if self.tracking_active:
            if person_in_roi:
                self.no_detection_start_time = None
                self.show_message = False
                
                # Publish tracking data for drone control
                if self.last_bbox is not None and self.last_depth is not None:
                    tracking_msg = PersonTracking()
                    tracking_msg.detected = True
                    tracking_msg.track_id = int(self.last_track_id) if self.last_track_id else 0
                    tracking_msg.bbox_x = self.last_bbox[0]
                    tracking_msg.bbox_y = self.last_bbox[1]
                    tracking_msg.bbox_w = self.last_bbox[2]
                    tracking_msg.bbox_h = self.last_bbox[3]
                    tracking_msg.depth_z = float(self.last_depth)  # Distance in meters
                    self.tracking_pub.publish(tracking_msg)
            else:
                # Start timer when person not detected
                if self.no_detection_start_time is None:
                    self.no_detection_start_time = time.time()
                
                elapsed = time.time() - self.no_detection_start_time
                
                # Show message after 1 second (prevents flashing from frame gaps)
                if elapsed >= 1.0:
                    self.show_message = True
                    self.last_bbox = None  # Clear box when showing message
                
                # Give up after 5 seconds
                if elapsed >= 5.0:
                    self.tracking_active = False
                    self.user_roi = None
                    self.last_bbox = None
                    self.show_message = False
                    self.get_logger().info("📡 No person for 5s: Returning to clean mode")
    
    def is_bbox_in_roi(self, bbox, roi):
        """Check bbox overlap with ROI"""
        b_x1, b_y1 = bbox[0], bbox[1]
        b_x2, b_y2 = bbox[0] + bbox[2], bbox[1] + bbox[3]
        r_x1, r_y1 = roi[0], roi[1]
        r_x2, r_y2 = roi[0] + roi[2], roi[1] + roi[3]
        
        if b_x2 < r_x1 or b_x1 > r_x2:
            return False
        if b_y2 < r_y1 or b_y1 > r_y2:
            return False
        return True
    
    def draw_message(self, frame, text, color):
        """Draw centered message box on frame"""
        h, w = frame.shape[:2]
        
        # Calculate text size
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 1.5
        thickness = 3
        text_size = cv2.getTextSize(text, font, font_scale, thickness)[0]
        
        # Center box
        box_w = text_size[0] + 60
        box_h = text_size[1] + 60
        box_x = (w - box_w) // 2
        box_y = (h - box_h) // 2
        
        # Draw semi-transparent background
        overlay = frame.copy()
        cv2.rectangle(overlay, (box_x, box_y), (box_x + box_w, box_y + box_h), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.7, frame, 0.3, 0, frame)
        
        # Draw border
        cv2.rectangle(frame, (box_x, box_y), (box_x + box_w, box_y + box_h), color, 4)
        
        # Draw text
        text_x = box_x + 30
        text_y = box_y + box_h - 30
        cv2.putText(frame, text, (text_x, text_y), font, font_scale, color, thickness)
    
    def destroy_node(self):
        """Cleanup"""
        try:
            if self.pipeline and self.pipeline.isRunning():
                self.pipeline.stop()
            if self.gst_pipeline:
                self.gst_pipeline.set_state(Gst.State.NULL)
        except:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
