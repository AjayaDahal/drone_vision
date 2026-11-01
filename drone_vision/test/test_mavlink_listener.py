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

"""Tests for decoding QGC target selections (DEBUG_FLOAT_ARRAY "TARGET")."""

from drone_vision.mavlink_listener import decode_name, roi_from_debug_array
from drone_vision.px4_link import mavlink
import pytest


def test_valid_selection():
    roi = roi_from_debug_array('TARGET', [0.1, 0.2, 0.3, 0.4] + [0.0] * 54, 'TARGET')
    assert roi == pytest.approx([0.1, 0.2, 0.3, 0.4])


def test_bytes_name_with_padding():
    assert decode_name(b'TARGET\x00\x00\x00\x00') == 'TARGET'


@pytest.mark.parametrize('name, data', [
    ('OTHER', [0.1, 0.2, 0.3, 0.4]),
    ('TARGET', [0.1, 0.2, 0.0, 0.4]),
    ('TARGET', [float('nan'), 0.2, 0.3, 0.4]),
    ('TARGET', [0.1, 0.2]),
])
def test_rejected_selections(name, data):
    assert roi_from_debug_array(name, data, 'TARGET') is None


def test_real_mavlink2_debug_float_array_round_trip():
    encoder = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    msg = encoder.debug_float_array_encode(0, b'TARGET', 0, [0.25, 0.3, 0.2, 0.5] + [0.0] * 54)
    parsed = mavlink.MAVLink(None).parse_buffer(msg.pack(encoder))[0]
    roi = roi_from_debug_array(parsed.name, list(parsed.data), 'TARGET')
    assert roi == pytest.approx([0.25, 0.3, 0.2, 0.5])


# ------------------------------------------------ premortem F4: follow the GCS address
def test_gcs_address_filtering():
    from drone_vision.mavlink_listener import gcs_address
    assert gcs_address(('192.168.4.23', 14550)) == '192.168.4.23'
    assert gcs_address(('127.0.0.1', 14550)) is None
    assert gcs_address(('0.0.0.0', 0)) is None
    assert gcs_address(None) is None


def _lan_ip():
    import socket
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('192.0.2.1', 9))
            ip = s.getsockname()[0]
    except OSError:
        return None
    return None if ip.startswith('127.') else ip


def test_learns_gcs_ip_from_qgc_heartbeat_and_dedupes_selection():
    import os
    import socket
    import time
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '199')
    from drone_vision.mavlink_listener import MavlinkListenerNode
    from pymavlink import mavutil
    import rclpy
    from rclpy.parameter import Parameter

    ip = _lan_ip()
    if ip is None:
        pytest.skip('no non-loopback IPv4 address on this machine')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('0.0.0.0', 0))
        port = s.getsockname()[1]
    context = rclpy.Context()
    rclpy.init(context=context)
    node = MavlinkListenerNode(context=context, parameter_overrides=[
        Parameter('mavlink_url', value=f'udpin:0.0.0.0:{port}')])
    published = []
    node.bbox_pub.publish = published.append
    qgc = mavutil.mavlink_connection(f'udpout:{ip}:{port}', source_system=255,
                                     source_component=190)
    try:
        qgc.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 192, 0, 4)
        for _ in range(2):
            qgc.mav.debug_float_array_send(0, b'TARGET', 0, [0.2, 0.3, 0.1, 0.4] + [0.0] * 54)
        deadline = time.time() + 2.0
        while time.time() < deadline and (node.gcs_host is None or not published):
            time.sleep(0.05)
            node.poll()
        assert node.gcs_host == ip
        assert len(published) == 1
    finally:
        qgc.close()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_latest_remote_sender_skips_router_loopback():
    from drone_vision.mavlink_listener import latest_remote_sender

    class Conn:
        clients_last_alive = {('127.0.0.1', 40000): 30.0, ('192.168.4.23', 14550): 20.0,
                              ('192.168.4.99', 14550): 10.0}
    assert latest_remote_sender(Conn()) == '192.168.4.23'
