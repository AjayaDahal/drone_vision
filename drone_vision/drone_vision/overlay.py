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

"""Video overlay drawing for camera_node (pure OpenCV/numpy, unit-testable)."""

from typing import Optional

import cv2
from drone_vision.target_selection import Track
import numpy as np

BLUE = (255, 0, 0)
WHITE = (255, 255, 255)
RED = (0, 0, 255)


def _clip(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def draw_target(frame: np.ndarray, track: Track, distance_m: Optional[float],
                fill_alpha: float = 0.25) -> None:
    """Translucent fill + corner brackets around the locked person; only the box is blended."""
    h, w = frame.shape[:2]
    x1 = _clip(int(track.x * w), 0, w - 1)
    y1 = _clip(int(track.y * h), 0, h - 1)
    x2 = _clip(int((track.x + track.width) * w), 0, w - 1)
    y2 = _clip(int((track.y + track.height) * h), 0, h - 1)
    if x2 <= x1 or y2 <= y1:
        return
    region = frame[y1:y2, x1:x2]
    tint = np.empty_like(region)
    tint[:] = BLUE
    cv2.addWeighted(tint, fill_alpha, region, 1.0 - fill_alpha, 0, dst=region)

    corner = max(8, min(40, (x2 - x1) // 3, (y2 - y1) // 3))
    for (cx, cy, dx, dy) in ((x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)):
        cv2.line(frame, (cx, cy), (cx + dx * corner, cy), BLUE, 4)
        cv2.line(frame, (cx, cy), (cx, cy + dy * corner), BLUE, 4)

    label = f'ID {track.track_id}' + ('' if distance_m is None else f'  {distance_m:.1f} m')
    text_y = y1 - 10 if y1 >= 30 else min(h - 5, y2 + 25)
    cv2.putText(frame, label, (x1, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, WHITE, 2)


def draw_banner(frame: np.ndarray, text: str, color=WHITE) -> None:
    """Small status text in the top-left corner (e.g. SEARCHING / LOST)."""
    cv2.putText(frame, text, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)


def draw_status(frame: np.ndarray, lines, color=WHITE) -> None:
    """Operator status strip at the bottom of the video (one entry per line)."""
    lines = [line for line in lines if line]
    if not lines:
        return
    h, w = frame.shape[:2]
    line_height = 28
    top = max(0, h - line_height * len(lines) - 10)
    region = frame[top:h, 0:w]
    cv2.addWeighted(np.zeros_like(region), 0.5, region, 0.5, 0, dst=region)
    for i, line in enumerate(lines):
        cv2.putText(frame, line[:90], (10, top + 22 + i * line_height),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)


def draw_message(frame: np.ndarray, text: str, color=RED) -> None:
    """Centred message box for operator events (e.g. no person in the selected area)."""
    h, w = frame.shape[:2]
    font, scale, thickness = cv2.FONT_HERSHEY_SIMPLEX, 1.0, 2
    (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
    bw, bh = min(w, tw + 40), th + 40
    bx, by = (w - bw) // 2, (h - bh) // 2
    region = frame[by:by + bh, bx:bx + bw]
    cv2.addWeighted(np.zeros_like(region), 0.6, region, 0.4, 0, dst=region)
    cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), color, 3)
    cv2.putText(frame, text, (bx + 20, by + bh - 20), font, scale, color, thickness)
