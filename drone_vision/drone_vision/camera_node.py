#!/usr/bin/env python3

# Copyright 2026 Ajaya Dahal
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
camera_node: OAK-D person detection and tracking, operator target lock, video to the GCS.

* On-device YOLOv6-nano spatial detection + ObjectTracker (DepthAI 3.x API), loaded from a
  pinned local NN archive so a model-zoo update can never change behaviour between test
  day and field day.
* An ROI on /vision/tracking_bbox ([x, y, w, h] normalized to the VIDEO, top-left origin)
  or the /vision/select_center_target service selects WHICH person to follow; the lock then
  follows that tracker ID (target_selection.py) and rejects implausible jumps (ID swaps).
* The detector sees a 4:3 field of view while the video is a 16:9 centre crop of it;
  frame_mapping.py converts between the two (measured on the OAK-D).
* Publishes /vision/person_tracking (PersonTracking) on every tracker update.
* Streams the annotated video (NV12 from the camera: half the USB bandwidth of BGR) as
  H.264/RTP to the ground station, retargeting automatically to the GCS address learned by
  mavlink_listener (/vision/gcs_host). A lighter profile is used on USB 2 links.
* Exits if the camera disappears (USB drop / brown-out) so the launch file can restart it.
"""

import math
import os
import signal
import threading
import time

import cv2
import depthai as dai
from drone_vision.frame_mapping import flip_box, flip_spatial, FrameMapping
from drone_vision.overlay import draw_banner, draw_message, draw_status, draw_target, RED
from drone_vision.ros_main import run
from drone_vision.target_selection import parse_roi, TargetLock, Track
from drone_vision_interfaces.msg import DroneControlStatus, PersonTracking
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

CENTER_ROI = (0.3, 0.15, 0.4, 0.7)
USB3_SPEEDS = ('SUPER', 'SUPER_PLUS')


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')
        defaults = {
            'gcs_host': 'auto',
            'gcs_host_fallback': '192.168.1.207',
            'video_port': 5600,
            'stream_enabled': True,
            'stream_width': 1280,
            'stream_height': 720,
            'stream_fps': 30.0,
            'usb2_stream_width': 960,
            'usb2_stream_height': 540,
            'usb2_stream_fps': 20.0,
            'stream_bitrate_kbps': 2000,
            'model_path':
                '~/.local/share/drone_vision/models/YOLOv6_Nano-R2_COCO_512x288.rvc2.tar.xz',
            'model': 'yolov6-nano',
            'model_cache_dir': '~/.depthai_cached_models',
            'model_auto_update': False,
            'camera_upside_down': False,
            'confidence_threshold': 0.5,
            'depth_lower_mm': 100,
            'depth_upper_mm': 10000,
            'bbox_scale_factor': 0.5,
            'search_timeout_s': 5.0,
            'lost_timeout_s': 3.0,
            'min_roi_overlap': 0.3,
            'max_center_jump': 0.25,
            'max_depth_jump_m': 2.0,
            'show_status_overlay': True,
            'frame_id': 'oak_rgb_camera_optical_frame',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        self.upside_down = bool(self.cfg['camera_upside_down'])

        self.target = TargetLock(search_timeout_s=float(self.cfg['search_timeout_s']),
                                 lost_timeout_s=float(self.cfg['lost_timeout_s']),
                                 min_overlap=float(self.cfg['min_roi_overlap']),
                                 max_center_jump=float(self.cfg['max_center_jump']),
                                 max_depth_jump_m=float(self.cfg['max_depth_jump_m']))
        self.lock = threading.Lock()
        self.display_track = None
        self.display_distance = None
        self.message = None
        self.message_until = 0.0
        self.status = None
        self.usb_warning = None
        self.stop_event = threading.Event()
        self.auto_gcs = str(self.cfg['gcs_host']).lower() == 'auto'
        self.gcs_host = str(self.cfg['gcs_host_fallback'] if self.auto_gcs
                            else self.cfg['gcs_host'])

        self.tracking_pub = self.create_publisher(PersonTracking, '/vision/person_tracking', 10)
        self.create_subscription(Float32MultiArray, '/vision/tracking_bbox', self.on_roi, 10)
        self.create_subscription(DroneControlStatus, '/drone_control/status', self.on_status, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/vision/gcs_host', self.on_gcs_host, latched)
        self.create_service(Trigger, '/vision/select_center_target', self.on_select_center)

        try:
            self._create_pipeline()
        except Exception as exc:
            self.get_logger().error(f'OAK-D unavailable ({exc}); exiting so it can be restarted')
            raise
        self.appsrc = None
        self.gst_pipeline = None
        if self.cfg['stream_enabled']:
            self._start_stream()
        self.worker = threading.Thread(target=self._run, name='oak_worker', daemon=True)
        self.worker.start()
        self.get_logger().info('camera_node ready - select a person in QGC or call '
                               '/vision/select_center_target')

    # ------------------------------------------------------------------ setup
    def _load_model(self, device, cache_dir: str):
        path = os.path.expanduser(str(self.cfg['model_path']))
        if path and os.path.isfile(path):
            self.get_logger().info(f'Using pinned model archive {path}')
            return dai.NNArchive(path)
        self.get_logger().warning(
            f"Pinned model {path!r} not found; resolving {self.cfg['model']!r} from the zoo "
            'cache (run deploy/setup_companion.sh to pin it)')
        description = dai.NNModelDescription(str(self.cfg['model']), device.getPlatformAsString())
        return dai.NNArchive(dai.getModelFromZoo(description, useCached=True,
                                                 cacheDirectory=cache_dir))

    def _create_pipeline(self) -> None:
        cache_dir = os.path.expanduser(str(self.cfg['model_cache_dir']))
        os.makedirs(cache_dir, exist_ok=True)
        os.environ['DEPTHAI_ZOO_CACHE_PATH'] = cache_dir
        if not self.cfg['model_auto_update']:
            os.environ['DEPTHAI_ZOO_INTERNET_CHECK'] = 'false'

        self.pipeline = dai.Pipeline()
        device = self.pipeline.getDefaultDevice()
        usb = device.getUsbSpeed().name
        if usb in USB3_SPEEDS:
            size = (int(self.cfg['stream_width']), int(self.cfg['stream_height']))
            fps = float(self.cfg['stream_fps'])
        else:
            size = (int(self.cfg['usb2_stream_width']), int(self.cfg['usb2_stream_height']))
            fps = float(self.cfg['usb2_stream_fps'])
            self.usb_warning = f'OAK-D on USB {usb}: use a blue USB3 port + USB3 cable'
            self.get_logger().warning(
                self.usb_warning + f' (streaming {size[0]}x{size[1]}@{fps:.0f})')
        self.stream_size, self.stream_fps = size, fps

        archive = self._load_model(device, cache_dir)
        nn_size = (archive.getInputWidth(), archive.getInputHeight())

        cam_rgb = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        mono_left = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        mono_right = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        stereo = self.pipeline.create(dai.node.StereoDepth)
        mono_left.requestOutput((640, 400)).link(stereo.left)
        mono_right.requestOutput((640, 400)).link(stereo.right)

        spatial_nn = self.pipeline.create(dai.node.SpatialDetectionNetwork).build(
            cam_rgb, stereo, archive)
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
            preview = cam_rgb.requestOutput(size, type=dai.ImgFrame.Type.NV12, fps=fps)
            self.q_preview = preview.createOutputQueue(maxSize=2, blocking=False)
        self.mapping = FrameMapping(nn_size[0], nn_size[1], size[0], size[1])

        self.pipeline.start()
        self.get_logger().info(
            f'OAK-D pipeline started: USB {usb}, detector {nn_size[0]}x{nn_size[1]}, video '
            f'{size[0]}x{size[1]}@{fps:.0f}, person label {self.person_label}'
            + (', camera upside down' if self.upside_down else ''))

    def _start_stream(self) -> None:
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst

        Gst.init(None)
        (w, h), fps = self.stream_size, int(self.stream_fps)
        self.gst = Gst
        self.gst_pipeline = Gst.parse_launch(
            'appsrc name=source is-live=true do-timestamp=true format=GST_FORMAT_TIME '
            f'caps=video/x-raw,format=BGR,width={w},height={h},framerate={fps}/1 ! '
            'queue max-size-buffers=2 leaky=downstream ! videoconvert ! '
            f"x264enc tune=zerolatency bitrate={int(self.cfg['stream_bitrate_kbps'])} "
            'speed-preset=ultrafast key-int-max=15 ! video/x-h264,stream-format=byte-stream ! '
            'h264parse ! rtph264pay config-interval=1 pt=96 ! '
            f"udpsink name=sink host={self.gcs_host} port={int(self.cfg['video_port'])} "
            'sync=false async=false')
        self.appsrc = self.gst_pipeline.get_by_name('source')
        self.udpsink = self.gst_pipeline.get_by_name('sink')
        self.gst_pipeline.set_state(Gst.State.PLAYING)
        self.get_logger().info(f"Streaming H.264 to udp://{self.gcs_host}:{self.cfg['video_port']}"
                               + (' (follows the GCS address automatically)' if self.auto_gcs
                                  else ''))

    # ------------------------------------------------------------------ inputs
    def on_roi(self, msg: Float32MultiArray) -> None:
        roi = parse_roi(list(msg.data))
        if roi is None:
            self.get_logger().warning(f'Ignoring invalid target selection {list(msg.data)}')
            return
        self._select(roi, 'Target selection received')

    def on_select_center(self, request, response):
        self._select(CENTER_ROI, 'Centre selection requested')
        response.success = True
        response.message = 'searching for the person nearest the image centre'
        return response

    def _select(self, roi_video, what: str) -> None:
        roi_nn = self.mapping.stream_to_nn(roi_video)
        with self.lock:
            self.target.select(roi_nn, time.monotonic())
        self._show_message(None)
        self.get_logger().info(f'{what}: [{roi_video[0]:.2f}, {roi_video[1]:.2f}, '
                               f'{roi_video[2]:.2f}, {roi_video[3]:.2f}] - searching')

    def on_status(self, msg: DroneControlStatus) -> None:
        self.status = (msg, time.monotonic())

    def on_gcs_host(self, msg: String) -> None:
        host = msg.data.strip()
        if not self.auto_gcs or not host or host == self.gcs_host:
            return
        self.gcs_host = host
        if self.gst_pipeline is not None:
            self.udpsink.set_property('host', host)
        self.get_logger().info(f'Video stream now sent to GCS {host}')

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
            except Exception as exc:  # queues raise once the pipeline or device stops
                if not self.stop_event.is_set():
                    self.get_logger().error(f'OAK-D stopped ({exc}); exiting for a restart')
                    os.kill(os.getpid(), signal.SIGTERM)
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
            box = (t.roi.x, t.roi.y, t.roi.width, t.roi.height)
            sc = t.spatialCoordinates
            spatial = (sc.x, sc.y, sc.z)
            if self.upside_down:
                box, spatial = flip_box(box), flip_spatial(spatial)
            tracks.append(Track(t.id, t.status.name, *box, spatial_mm=spatial))
        with self.lock:
            track, event = self.target.update(tracks, time.monotonic())
            locked_id = self.target.locked_id
        if event:
            self.get_logger().info(event)
            problem = any(word in event for word in ('lost', 'gave up', 'no person', 'jumped'))
            self._show_message(event if problem else None)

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

    def _status_lines(self):
        lines = [self.usb_warning]
        if self.status is None or time.monotonic() - self.status[1] > 2.0:
            lines.insert(0, 'FOLLOW: no status from drone_control')
            return lines
        s = self.status[0]
        summary = f'FOLLOW {s.state} | {s.flight_mode}'
        if s.state == 'TRACKING' and math.isfinite(s.target_range_m):
            summary += f' | {s.target_range_m:.1f} m'
        lines.insert(0, summary)
        if s.last_event and s.state in ('FAILSAFE', 'DISABLED', 'NO_LINK'):
            lines.append(s.last_event)
        if not s.px4_config_ok:
            lines.append('PX4 CONFIG: ' + s.px4_config_issues)
        if s.health_warnings:
            lines.append('PI: ' + s.health_warnings)
        return lines

    def _handle_frame(self, img) -> None:
        frame = img.getCvFrame()
        if self.upside_down:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        track = self.display_track
        if track is not None:
            box = self.mapping.nn_to_stream((track.x, track.y, track.width, track.height))
            draw_target(frame, Track(track.track_id, track.status, *box), self.display_distance)
        if self.target.state != TargetLock.IDLE:
            draw_banner(frame, self.target.state)
        if self.message and time.monotonic() < self.message_until:
            draw_message(frame, self.message)
        if self.cfg['show_status_overlay']:
            lines = self._status_lines()
            warn = self.status is None or self.status[0].state in ('FAILSAFE', 'NO_LINK')
            draw_status(frame, lines, RED if warn else (255, 255, 255))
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
