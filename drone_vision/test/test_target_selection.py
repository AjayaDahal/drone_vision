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


def centre_gradually(lock, track_id=7, start=0.08, end=0.42, extra=()):
    """Slide the box across over ~1 s at 10 Hz, as when the drone yaws toward the person."""
    track = None
    steps = 12
    for i in range(1, steps + 1):
        x = start + (end - start) * i / steps
        track, _ = lock.update([person(track_id, x)] + list(extra), now=0.1 + 0.1 * i)
    return track


def test_target_stays_locked_after_drone_centres_it():
    lock = locked_on_left_person()
    track = centre_gradually(lock)
    assert track is not None and track.track_id == 7


def test_stranger_in_original_roi_does_not_steal_lock():
    lock = locked_on_left_person()
    track = centre_gradually(lock, extra=[person(9, 0.08)])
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


# ------------------------------------------------- premortem F16: tracker ID swap guard
def test_locked_id_teleporting_across_the_frame_is_treated_as_swap():
    lock = locked_on_left_person()
    track, event = lock.update([person(7, 0.70)], now=0.2)
    assert track is None and 'ID swap' in event
    assert lock.state == TargetLock.LOST


def test_swapped_id_is_never_followed_while_it_stays_away():
    lock = locked_on_left_person()
    lock.update([person(7, 0.70)], now=0.2)
    track, _ = lock.update([person(7, 0.71)], now=0.3)
    assert track is None


def test_depth_jump_counts_as_swap():
    lock = locked_on_left_person()
    far = Track(track_id=7, status=TRACKED, x=0.08, y=0.2, width=0.15, height=0.6,
                spatial_mm=(0.0, 0.0, 7000.0))
    track, event = lock.update([far], now=0.2)
    assert track is None and 'ID swap' in event


def test_normal_walking_motion_keeps_lock():
    lock = locked_on_left_person()
    for i in range(1, 10):
        track, _ = lock.update([person(7, 0.08 + 0.04 * i)], now=0.1 + 0.1 * i)
        assert track is not None


def test_plausible_reappearance_after_occlusion_reacquires():
    lock = locked_on_left_person()
    lock.update([person(7, 0.08, status=LOST)], now=0.2)
    track, event = lock.update([person(7, 0.45)], now=1.2)
    assert track is not None and 'reacquired' in event
