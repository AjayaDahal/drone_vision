#!/usr/bin/env python3
"""
camera_node: OAK-D person detection and tracking, operator target lock, video to the GCS.

* On-device YOLOv6-nano spatial detection + ObjectTracker (DepthAI 3.x API).
* An ROI on /vision/tracking_bbox ([x, y, w, h], normalized, top-left origin; sent from QGC
  via mavlink_listener) selects WHICH person to follow; the lock then follows that tracker ID
  (see target_selection.py), so centring the person or a stranger crossing the ROI cannot
  break or steal the lock.
* Publishes /vision/person_tracking (PersonTracking) on every tracker update: box CENTER,
  spatial position in the camera optical frame (x right, y down, z forward, meters), and
  detected=false whenever the locked person is not currently tracked.
* Optionally streams the annotated preview as H.264/RTP to the ground station.
"""

import math
import os
import threading
import time

import depthai as dai
from drone_vision.overlay import draw_banner, draw_message, draw_target
from drone_vision.ros_main import run
from drone_vision.target_selection import parse_roi, TargetLock, Track
from drone_vision_interfaces.msg import PersonTracking
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')
        defaults = {
            'gcs_host': '192.168.1.207',
            'video_port': 5600,
            'stream_enabled': True,
            'stream_width': 1280,
            'stream_height': 720,
            'stream_fps': 30.0,
            'stream_bitrate_kbps': 2000,
            'model': 'yolov6-nano',
            'model_cache_dir': '~/.depthai_cached_models',
            'confidence_threshold': 0.5,
            'depth_lower_mm': 100,
            'depth_upper_mm': 10000,
            'bbox_scale_factor': 0.5,
            'search_timeout_s': 5.0,
            'lost_timeout_s': 3.0,
            'min_roi_overlap': 0.3,
            'frame_id': 'oak_rgb_camera_optical_frame',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}

        self.target = TargetLock(search_timeout_s=float(self.cfg['search_timeout_s']),
                                 lost_timeout_s=float(self.cfg['lost_timeout_s']),
                                 min_overlap=float(self.cfg['min_roi_overlap']))
        self.lock = threading.Lock()
        self.display_track = None
        self.display_distance = None
        self.message = None
        self.message_until = 0.0
        self.stop_event = threading.Event()

        self.tracking_pub = self.create_publisher(PersonTracking, '/vision/person_tracking', 10)
        self.create_subscription(Float32MultiArray, '/vision/tracking_bbox', self.on_roi, 10)

        self._create_pipeline()
        self.appsrc = None
        self.gst_pipeline = None
        if self.cfg['stream_enabled']:
            self._start_stream()
        self.worker = threading.Thread(target=self._run, name='oak_worker', daemon=True)
        self.worker.start()
        self.get_logger().info('camera_node ready - waiting for a target selection on '
                               '/vision/tracking_bbox')

    # ------------------------------------------------------------------ setup
    def _create_pipeline(self) -> None:
        cache_dir = os.path.expanduser(str(self.cfg['model_cache_dir']))
        if cache_dir:
            os.makedirs(cache_dir, exist_ok=True)
            os.environ['DEPTHAI_ZOO_CACHE_PATH'] = cache_dir
            self.get_logger().info(f'DepthAI model cache: {cache_dir}')

        self.pipeline = dai.Pipeline()
        cam_rgb = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        mono_left = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        mono_right = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)

        stereo = self.pipeline.create(dai.node.StereoDepth)
        mono_left.requestOutput((640, 400)).link(stereo.left)
        mono_right.requestOutput((640, 400)).link(stereo.right)

        spatial_nn = self.pipeline.create(dai.node.SpatialDetectionNetwork).build(
            cam_rgb, stereo, str(self.cfg['model']))
        spatial_nn.setConfidenceThreshold(float(self.cfg['confidence_threshold']))
        spatial_nn.input.setBlocking(False)
        spatial_nn.setBoundingBoxScaleFactor(float(self.cfg['bbox_scale_factor']))
        spatial_nn.setDepthLowerThreshold(int(self.cfg['depth_lower_mm']))
        spatial_nn.setDepthUpperThreshold(int(self.cfg['depth_upper_mm']))
        labels = list(spatial_nn.getClasses() or [])
        self.person_label = labels.index('person') if 'person' in labels else 0

        tracker = self.pipeline.create(dai.node.ObjectTracker)
        tracker.setDetectionLabelsToTrack([self.person_label])
        tracker.setTrackerType(dai.TrackerType.SHORT_TERM_IMAGELESS)
        tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.SMALLEST_ID)
        spatial_nn.passthrough.link(tracker.inputTrackerFrame)
        spatial_nn.passthrough.link(tracker.inputDetectionFrame)
        spatial_nn.out.link(tracker.inputDetections)

        self.q_tracklets = tracker.out.createOutputQueue(maxSize=4, blocking=False)
        self.q_preview = None
        if self.cfg['stream_enabled']:
            preview = cam_rgb.requestOutput(
                (int(self.cfg['stream_width']), int(self.cfg['stream_height'])),
                type=dai.ImgFrame.Type.BGR888p, fps=float(self.cfg['stream_fps']))
            self.q_preview = preview.createOutputQueue(maxSize=2, blocking=False)

        self.pipeline.start()
        self.get_logger().info(f"OAK-D pipeline started (model {self.cfg['model']}, person "
                               f'label {self.person_label})')

    def _start_stream(self) -> None:
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst

        Gst.init(None)
        c = self.cfg
        self.gst = Gst
        self.gst_pipeline = Gst.parse_launch(
            'appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME '
            f"caps=video/x-raw,format=BGR,width={c['stream_width']},height={c['stream_height']},"
            f"framerate={int(c['stream_fps'])}/1 ! "
            'queue max-size-buffers=2 leaky=downstream ! videoconvert ! '
            f"x264enc tune=zerolatency bitrate={int(c['stream_bitrate_kbps'])} "
            'speed-preset=ultrafast key-int-max=15 ! video/x-h264,stream-format=byte-stream ! '
            'h264parse ! rtph264pay config-interval=1 pt=96 ! '
            f"udpsink host={c['gcs_host']} port={int(c['video_port'])} sync=false async=false")
        self.appsrc = self.gst_pipeline.get_by_name('source')
        self.gst_pipeline.set_state(Gst.State.PLAYING)
        self.get_logger().info(f"Streaming H.264 to udp://{c['gcs_host']}:{c['video_port']}")

    # ------------------------------------------------------------------ inputs
    def on_roi(self, msg: Float32MultiArray) -> None:
        roi = parse_roi(list(msg.data))
        if roi is None:
            self.get_logger().warning(f'Ignoring invalid target selection {list(msg.data)}')
            return
        with self.lock:
            self.target.select(roi, time.monotonic())
        self._show_message(None)
        self.get_logger().info('Target selection received: [{:.2f}, {:.2f}, {:.2f}, {:.2f}] - '
                               'searching for a person in it'.format(*roi))

    def _show_message(self, text, seconds=3.0) -> None:
        self.message = text
        self.message_until = time.monotonic() + seconds

    # ------------------------------------------------------------------ worker
    def _run(self) -> None:
        pacing_queue = self.q_preview or self.q_tracklets
        while not self.stop_event.is_set():
            try:
                paced = pacing_queue.get()
                pending = self.q_tracklets.tryGetAll() if pacing_queue is self.q_preview else []
            except Exception as exc:  # queues raise once the pipeline stops
                if not self.stop_event.is_set():
                    self.get_logger().error(f'OAK-D queue error, stopping worker: {exc}')
                return
            if pacing_queue is self.q_tracklets:
                pending, paced = [paced], None
            for tracklets in pending:
                self._handle_tracklets(tracklets)
            if paced is not None:
                self._handle_frame(paced)

    def _handle_tracklets(self, msg) -> None:
        tracks = []
        for t in msg.tracklets:
            if t.label != self.person_label:
                continue
            sc = t.spatialCoordinates
            tracks.append(Track(track_id=t.id, status=t.status.name, x=t.roi.x, y=t.roi.y,
                                width=t.roi.width, height=t.roi.height,
                                spatial_mm=(sc.x, sc.y, sc.z)))
        with self.lock:
            track, event = self.target.update(tracks, time.monotonic())
            locked_id = self.target.locked_id
        if event:
            self.get_logger().info(event)
            if 'lost' in event or 'gave up' in event or 'no person' in event:
                self._show_message(event)
            else:
                self._show_message(None)

        out = PersonTracking()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = str(self.cfg['frame_id'])
        out.track_id = -1 if locked_id is None else int(locked_id)
        distance = None
        if track is not None:
            out.detected = True
            out.center_x, out.center_y = (float(v) for v in track.center)
            out.width, out.height = float(track.width), float(track.height)
            x, y, z = (v / 1000.0 for v in track.spatial_mm)
            out.spatial_valid = z > 0.0 and all(math.isfinite(v) for v in (x, y, z))
            if out.spatial_valid:
                out.x_m, out.y_m, out.z_m = float(x), float(y), float(z)
                distance = math.hypot(x, z)
            self.get_logger().info(
                f'Tracking ID {track.track_id}: centre ({out.center_x:.2f}, {out.center_y:.2f}) '
                + (f'range {distance:.2f} m' if distance is not None else 'no depth'),
                throttle_duration_sec=1.0)
        self.display_track = track
        self.display_distance = distance
        self.tracking_pub.publish(out)

    def _handle_frame(self, img) -> None:
        frame = img.getCvFrame()
        state = self.target.state
        if self.display_track is not None:
            draw_target(frame, self.display_track, self.display_distance)
        if state != TargetLock.IDLE:
            draw_banner(frame, state)
        if self.message and time.monotonic() < self.message_until:
            draw_message(frame, self.message)
        if self.appsrc is not None:
            data = frame.tobytes()
            buf = self.gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            self.appsrc.emit('push-buffer', buf)

    def destroy_node(self):
        self.stop_event.set()
        try:
            self.pipeline.stop()
        except Exception as exc:  # best effort during shutdown
            self.get_logger().warning(f'pipeline stop: {exc}')
        self.worker.join(timeout=2.0)
        if self.gst_pipeline is not None:
            self.gst_pipeline.set_state(self.gst.State.NULL)
        super().destroy_node()


def main(args=None):
    run(CameraNode, args)


if __name__ == '__main__':
    main()
