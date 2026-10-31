"""Detector <-> video coordinate mapping (premortem F31) and upside-down mounting (F7)."""

from drone_vision.frame_mapping import flip_box, flip_spatial, FrameMapping
import pytest


def test_matches_measurement_on_the_oak_d():
    """Template matching on the real camera: 16:9 stream = y 0.125..0.875 of the 4:3 NN frame."""
    m = FrameMapping(512, 384, 1280, 720)
    assert m.stream_to_nn((0.0, 0.0, 1.0, 1.0)) == pytest.approx((0.0, 0.125, 1.0, 0.75))


def test_round_trip():
    m = FrameMapping(512, 384, 960, 540)
    box = (0.2, 0.3, 0.1, 0.4)
    assert m.nn_to_stream(m.stream_to_nn(box)) == pytest.approx(box)


def test_same_aspect_is_identity():
    m = FrameMapping(512, 384, 960, 720)
    assert m.nn_to_stream((0.1, 0.2, 0.3, 0.4)) == pytest.approx((0.1, 0.2, 0.3, 0.4))


def test_narrower_stream_crops_horizontally():
    m = FrameMapping(1280, 720, 512, 384)
    assert m.stream_to_nn((0.0, 0.0, 1.0, 1.0)) == pytest.approx((0.125, 0.0, 0.75, 1.0))


def test_person_box_drawn_in_the_right_place():
    m = FrameMapping(512, 384, 1280, 720)
    # a person spanning NN rows 0.2..0.8 occupies video rows 0.1..0.9
    x, y, w, h = m.nn_to_stream((0.4, 0.2, 0.2, 0.6))
    assert (y, y + h) == pytest.approx((0.1, 0.9))


def test_upside_down_flip():
    assert flip_box((0.1, 0.2, 0.3, 0.4)) == pytest.approx((0.6, 0.4, 0.3, 0.4))
    assert flip_spatial((0.5, -0.2, 3.0)) == (-0.5, 0.2, 3.0)
