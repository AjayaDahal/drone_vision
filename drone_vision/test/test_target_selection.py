"""Unit tests for operator target selection / track-ID locking (audit H6)."""

from drone_vision.target_selection import (
    LOST, overlap_score, parse_roi, REMOVED, TargetLock, Track, TRACKED)
import pytest


def person(track_id, x, y=0.2, w=0.15, h=0.6, status=TRACKED):
    return Track(track_id=track_id, status=status, x=x, y=y, width=w, height=h,
                 spatial_mm=(0.0, 0.0, 3000.0))


def locked_on_left_person():
    lock = TargetLock()
    lock.select((0.05, 0.2, 0.2, 0.6), now=0.0)
    track, event = lock.update([person(7, 0.08)], now=0.1)
    assert track.track_id == 7 and 'locked' in event
    return lock


def test_target_stays_locked_after_drone_centres_it():
    lock = locked_on_left_person()
    track, _ = lock.update([person(7, 0.42)], now=0.2)
    assert track is not None and track.track_id == 7


def test_stranger_in_original_roi_does_not_steal_lock():
    lock = locked_on_left_person()
    track, _ = lock.update([person(7, 0.42), person(9, 0.08)], now=0.2)
    assert track.track_id == 7


def test_short_occlusion_is_tolerated_then_reacquired():
    lock = locked_on_left_person()
    track, event = lock.update([person(7, 0.42, status=LOST)], now=0.2)
    assert track is None and 'lost' in event
    assert lock.state == TargetLock.LOST
    track, event = lock.update([person(7, 0.43)], now=1.0)
    assert track.track_id == 7 and 'reacquired' in event


def test_lock_released_after_timeout():
    lock = locked_on_left_person()
    lock.update([], now=0.2)
    track, event = lock.update([person(9, 0.4)], now=4.0)
    assert track is None and 'gave up' in event
    assert lock.state == TargetLock.IDLE


def test_lock_released_when_tracker_removes_id():
    lock = locked_on_left_person()
    lock.update([person(7, 0.4, status=LOST)], now=0.2)
    _, event = lock.update([person(7, 0.4, status=REMOVED)], now=0.3)
    assert 'gave up' in event


def test_small_click_box_on_torso_selects_person():
    lock = TargetLock()
    lock.select((0.45, 0.4, 0.03, 0.03), now=0.0)
    track, _ = lock.update([person(3, 0.4)], now=0.1)
    assert track is not None and track.track_id == 3


def test_closest_to_roi_centre_wins_among_equal_overlaps():
    lock = TargetLock()
    lock.select((0.0, 0.0, 1.0, 1.0), now=0.0)
    track, _ = lock.update([person(1, 0.05), person(2, 0.43)], now=0.1)
    assert track.track_id == 2


def test_search_times_out_without_person():
    lock = TargetLock()
    lock.select((0.1, 0.1, 0.2, 0.2), now=0.0)
    assert lock.update([person(1, 0.7)], now=1.0) == (None, None)
    track, event = lock.update([person(1, 0.7)], now=6.0)
    assert track is None and 'no person' in event


def test_overlap_score():
    track = person(1, 0.4, y=0.2, w=0.2, h=0.6)
    assert overlap_score(track, (0.45, 0.4, 0.05, 0.05)) == pytest.approx(1.0)
    assert overlap_score(track, (0.8, 0.0, 0.1, 0.1)) == 0.0


@pytest.mark.parametrize('values, expected', [
    ([0.1, 0.2, 0.3, 0.4], (0.1, 0.2, 0.3, 0.4)),
    ([-0.1, 0.2, 0.3, 0.4], (0.0, 0.2, 0.2, 0.4)),
    ([0.1, 0.2, 0.0, 0.4], None),
    ([float('nan'), 0.2, 0.3, 0.4], None),
    ([0.1, 0.2, 0.3], None),
])
def test_parse_roi(values, expected):
    result = parse_roi(values)
    if expected is None:
        assert result is None
    else:
        assert result == pytest.approx(expected)
