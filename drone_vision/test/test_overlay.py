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

"""Overlay must not brighten the stream or hide the person (audit M1)."""

from drone_vision.overlay import draw_message, draw_target
from drone_vision.target_selection import Track, TRACKED
import numpy as np


def test_pixels_outside_box_are_untouched():
    frame = np.full((720, 1280, 3), 150, np.uint8)
    draw_target(frame, Track(1, TRACKED, 0.4, 0.3, 0.2, 0.4), 2.3)
    assert (frame[700, 10] == 150).all()
    assert (frame[10, 1270] == 150).all()


def test_box_fill_is_translucent_so_person_stays_visible():
    frame = np.full((720, 1280, 3), 150, np.uint8)
    draw_target(frame, Track(1, TRACKED, 0.4, 0.3, 0.2, 0.4), None)
    inside = frame[360, 640]
    assert inside[0] < 255 and inside[1] > 100 and inside[2] > 100


def test_box_at_frame_edge_does_not_crash():
    frame = np.zeros((720, 1280, 3), np.uint8)
    draw_target(frame, Track(1, TRACKED, 0.95, -0.1, 0.2, 0.5), 1.0)
    draw_target(frame, Track(1, TRACKED, 1.2, 0.5, 0.1, 0.1), 1.0)


def test_message_box_fits_frame():
    frame = np.zeros((288, 512, 3), np.uint8)
    draw_message(frame, 'No person detected in selected area')


def test_status_strip_only_touches_the_bottom_of_the_frame():
    from drone_vision.overlay import draw_status
    frame = np.full((540, 960, 3), 150, np.uint8)
    draw_status(frame, ['TRACKING | OFFBOARD | 2.1 m', 'PX4 CONFIG: GF_ACTION=None'])
    assert (frame[10, 10] == 150).all()
    assert not (frame[530, 5] == 150).all()
    draw_status(frame, [])
