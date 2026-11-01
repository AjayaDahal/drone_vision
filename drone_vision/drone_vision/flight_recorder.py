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
flight_recorder: rosbag flight logs while the vehicle is armed, within a disk-space budget.

A recording starts when PX4 reports armed (over a live link) and stops `stop_delay_s` after a
confirmed disarm. If the autopilot link or drone_control goes silent mid-flight the recording
continues (that is exactly the data an investigation needs) until `link_lost_stop_s`.
Recordings go to <log_dir>/flight_<date>-<time>; the oldest are deleted to keep all of them
under `max_total_mb`, so a companion computer left powered on never fills its SD card.
Nothing else in log_dir (and nothing in ~/.ros/log) is ever deleted.
"""

import os
import shutil
import signal
import subprocess
import time
from typing import List, Optional, Sequence, Tuple

from drone_vision.ros_main import run
from drone_vision_interfaces.msg import DroneControlStatus
from rclpy.node import Node

DEFAULT_TOPICS = ['/drone_control/status', '/vision/person_tracking', '/vision/tracking_bbox',
                  '/vision/gcs_host', '/rosout']
PREFIX = 'flight_'


def default_command() -> List[str]:
    """`ros2 bag record`, closed cleanly (SIGINT) if this node is ever killed outright."""
    command = ['ros2', 'bag', 'record']
    if shutil.which('setpriv'):
        command = ['setpriv', '--pdeathsig', 'INT', '--'] + command
    return command


class RecordingPolicy:
    """Decide from successive (armed, link_ok) observations whether to record (pure)."""

    def __init__(self, stop_delay_s: float = 10.0, link_lost_stop_s: float = 300.0):
        self.stop_delay_s = stop_delay_s
        self.link_lost_stop_s = link_lost_stop_s
        self.recording = False
        self.disarmed_since: Optional[float] = None
        self.silent_since: Optional[float] = None

    def update(self, now: float, armed: bool, link_ok: bool) -> bool:
        if not self.recording:
            if armed and link_ok:
                self.recording = True
                self.disarmed_since = self.silent_since = None
            return self.recording
        if not link_ok:
            self.disarmed_since = None  # a stale "disarmed" proves nothing
            if self.silent_since is None:
                self.silent_since = now
            if now - self.silent_since >= self.link_lost_stop_s:
                self.recording = False
            return self.recording
        self.silent_since = None
        if armed:
            self.disarmed_since = None
            return True
        if self.disarmed_since is None:
            self.disarmed_since = now
        if now - self.disarmed_since >= self.stop_delay_s:
            self.recording = False
        return self.recording


def plan_pruning(entries: Sequence[Tuple[str, int]], max_total_bytes: int,
                 keep: Optional[str] = None) -> List[str]:
    """
    Choose recordings to delete, oldest first, so the rest fit in max_total_bytes.

    entries: (name, size_bytes); names sort chronologically. `keep` (the active recording)
    is never chosen.
    """
    total = sum(size for _, size in entries)
    doomed = []
    for name, size in sorted(entries):
        if total <= max_total_bytes:
            break
        if name == keep:
            continue
        doomed.append(name)
        total -= size
    return doomed


def _tree_size(path: str) -> int:
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return total


def prune_recordings(log_dir: str, max_total_bytes: int, keep: Optional[str] = None) -> List[str]:
    """Delete the oldest flight_* recordings in log_dir beyond the budget; return their names."""
    try:
        names = [n for n in os.listdir(log_dir)
                 if n.startswith(PREFIX) and os.path.isdir(os.path.join(log_dir, n))]
    except OSError:
        return []
    doomed = plan_pruning([(n, _tree_size(os.path.join(log_dir, n))) for n in names],
                          max_total_bytes, keep)
    for name in doomed:
        shutil.rmtree(os.path.join(log_dir, name), ignore_errors=True)
    return doomed


class FlightRecorderNode(Node):

    def __init__(self, clock=time.monotonic, command: Optional[List[str]] = None,
                 **node_kwargs):
        super().__init__('flight_recorder', **node_kwargs)
        self.clock = clock
        self.command = command or default_command()
        p = self.declare_parameter
        self.log_dir = os.path.expanduser(str(p('log_dir', '~/drone_vision_logs').value))
        self.topics = list(p('topics', DEFAULT_TOPICS).value)
        self.max_total_bytes = int(float(p('max_total_mb', 2000.0).value) * 1e6)
        self.max_bag_bytes = int(float(p('max_bag_size_mb', 100.0).value) * 1e6)
        self.status_timeout_s = float(p('status_timeout_s', 3.0).value)
        self.policy = RecordingPolicy(float(p('stop_delay_s', 10.0).value),
                                      float(p('link_lost_stop_s', 300.0).value))
        os.makedirs(self.log_dir, exist_ok=True)
        self.status: Optional[DroneControlStatus] = None
        self.status_time: Optional[float] = None
        self.proc: Optional[subprocess.Popen] = None
        self.current: Optional[str] = None
        self.create_subscription(DroneControlStatus, '/drone_control/status', self.on_status, 10)
        self.create_timer(1.0, self.step)
        self._prune()
        self.get_logger().info(
            f'Flight logs go to {self.log_dir} while armed '
            f'(kept under {self.max_total_bytes / 1e6:.0f} MB)')

    def on_status(self, msg: DroneControlStatus) -> None:
        self.status, self.status_time = msg, self.clock()

    def step(self) -> None:
        now = self.clock()
        fresh = self.status is not None and now - self.status_time <= self.status_timeout_s
        want = self.policy.update(now, bool(fresh and self.status.armed),
                                  bool(fresh and self.status.link_ok))
        if self.proc is not None and self.proc.poll() is not None:
            self.get_logger().error(
                f'rosbag recorder exited unexpectedly (code {self.proc.returncode})')
            self.proc = self.current = None
        if want and self.proc is None:
            self.start()
        elif not want and self.proc is not None:
            self.stop()

    def start(self) -> None:
        name = PREFIX + time.strftime('%Y%m%d-%H%M%S')
        suffix = 1
        while os.path.exists(os.path.join(self.log_dir, name)):
            suffix += 1
            name = PREFIX + time.strftime('%Y%m%d-%H%M%S') + f'_{suffix}'
        cmd = self.command + ['-o', os.path.join(self.log_dir, name),
                              '--max-bag-size', str(self.max_bag_bytes)] + self.topics
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                     start_new_session=True)
        self.current = name
        self._prune()
        self.get_logger().info(f'Vehicle armed: recording flight log {name}')

    def stop(self) -> None:
        proc, name = self.proc, self.current
        self.proc = self.current = None
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10.0)
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        self.get_logger().info(f'Flight log {name} closed')
        self._prune()

    def _prune(self) -> None:
        for name in prune_recordings(self.log_dir, self.max_total_bytes, keep=self.current):
            self.get_logger().info(f'Deleted old flight log {name} (disk budget)')

    def destroy_node(self):
        if self.proc is not None:
            self.stop()
        super().destroy_node()


def main(args=None):
    run(FlightRecorderNode, args)


if __name__ == '__main__':
    main()
