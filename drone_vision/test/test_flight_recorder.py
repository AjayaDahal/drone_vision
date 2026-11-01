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

"""Tests for the flight recorder: when it records, what it deletes, and process handling."""

import os
import sys
import time

from drone_vision.flight_recorder import plan_pruning, prune_recordings, RecordingPolicy
import pytest


def test_records_from_arming_until_confirmed_disarm():
    policy = RecordingPolicy(stop_delay_s=10.0, link_lost_stop_s=300.0)
    assert not policy.update(0.0, armed=False, link_ok=True)
    assert policy.update(1.0, armed=True, link_ok=True)
    assert policy.update(60.0, armed=True, link_ok=True)
    assert policy.update(61.0, armed=False, link_ok=True)  # landed: keep the touchdown
    assert policy.update(70.9, armed=False, link_ok=True)
    assert not policy.update(71.0, armed=False, link_ok=True)


def test_rearming_during_stop_delay_keeps_one_recording():
    policy = RecordingPolicy(stop_delay_s=10.0)
    policy.update(0.0, True, True)
    policy.update(5.0, False, True)
    assert policy.update(9.0, True, True)
    assert policy.update(18.0, False, True)
    assert policy.update(27.0, False, True)
    assert not policy.update(28.0, False, True)


def test_link_loss_in_flight_keeps_recording_until_limit():
    policy = RecordingPolicy(stop_delay_s=10.0, link_lost_stop_s=300.0)
    policy.update(0.0, True, True)
    assert policy.update(10.0, armed=False, link_ok=False)  # stale status proves nothing
    assert policy.update(309.0, armed=False, link_ok=False)
    assert not policy.update(310.0, armed=False, link_ok=False)


def test_stale_armed_flag_without_link_does_not_start_recording():
    policy = RecordingPolicy()
    assert not policy.update(0.0, armed=True, link_ok=False)


def test_pruning_deletes_oldest_first_and_never_the_active_recording():
    entries = [('flight_20261003-100000', 600), ('flight_20261001-100000', 600),
               ('flight_20261002-100000', 600)]
    assert plan_pruning(entries, 2000) == []
    assert plan_pruning(entries, 1300) == ['flight_20261001-100000']
    assert plan_pruning(entries, 100, keep='flight_20261003-100000') == [
        'flight_20261001-100000', 'flight_20261002-100000']


def test_prune_recordings_touches_only_flight_directories(tmp_path):
    for name in ('flight_20261001-100000', 'flight_20261002-100000', 'flight_20261003-100000',
                 'rosbag2_2026_10_01-10_00_00', 'notes'):
        (tmp_path / name).mkdir()
        (tmp_path / name / 'data.db3').write_bytes(b'x' * 600)
    deleted = prune_recordings(str(tmp_path), 1300)
    assert deleted == ['flight_20261001-100000']
    assert sorted(os.listdir(tmp_path)) == [
        'flight_20261002-100000', 'flight_20261003-100000', 'notes',
        'rosbag2_2026_10_01-10_00_00']


# Behaves like `ros2 bag record -o DIR ...`: creates DIR, writes metadata.yaml on SIGINT.
FAKE_RECORDER = '''
import os, signal, sys, time
out = sys.argv[sys.argv.index("-o") + 1]
os.makedirs(out)
def close(*_):
    open(os.path.join(out, "metadata.yaml"), "w").write("closed")
    sys.exit(0)
signal.signal(signal.SIGINT, close)
while True:
    time.sleep(0.05)
'''


class FakeClock:

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


@pytest.fixture
def recorder(tmp_path):
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '199')
    from drone_vision.flight_recorder import FlightRecorderNode
    import rclpy
    from rclpy.parameter import Parameter

    context = rclpy.Context()
    rclpy.init(context=context)
    clock = FakeClock()
    node = FlightRecorderNode(clock=clock, command=[sys.executable, '-c', FAKE_RECORDER],
                              context=context,
                              parameter_overrides=[Parameter('log_dir', value=str(tmp_path))])
    yield node, clock, tmp_path
    try:
        node.destroy_node()
    except Exception:  # already destroyed by the test
        pass
    rclpy.shutdown(context=context)


def _status(armed, link_ok):
    from drone_vision_interfaces.msg import DroneControlStatus
    msg = DroneControlStatus()
    msg.armed, msg.link_ok = armed, link_ok
    return msg


def _wait_for(predicate, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end and not predicate():
        time.sleep(0.05)
    return predicate()


def test_node_records_one_closed_log_per_flight(recorder):
    node, clock, log_dir = recorder
    node.on_status(_status(armed=False, link_ok=True))
    node.step()
    assert node.proc is None
    clock.t = 1.0
    node.on_status(_status(armed=True, link_ok=True))
    node.step()
    assert node.proc is not None
    flight = log_dir / node.current
    assert node.current.startswith('flight_') and _wait_for(flight.exists)
    for t in (2.0, 3.0, 13.5):
        clock.t = t
        node.on_status(_status(armed=False, link_ok=True))
        node.step()
    assert node.proc is None
    assert (flight / 'metadata.yaml').read_text() == 'closed'


def test_shutdown_while_armed_closes_the_log(recorder):
    node, clock, log_dir = recorder
    node.on_status(_status(armed=True, link_ok=True))
    node.step()
    flight = log_dir / node.current
    assert _wait_for(flight.exists)
    node.destroy_node()
    assert (flight / 'metadata.yaml').read_text() == 'closed'


def test_recorder_crash_is_reported_and_restarted(recorder):
    node, clock, log_dir = recorder
    node.on_status(_status(armed=True, link_ok=True))
    node.step()
    first = node.current
    assert _wait_for((log_dir / first).exists)
    node.proc.kill()
    node.proc.wait()
    clock.t = 1.0
    node.on_status(_status(armed=True, link_ok=True))
    node.step()
    assert node.proc is not None and node.current != first
