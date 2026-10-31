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
