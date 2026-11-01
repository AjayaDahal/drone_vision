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
Operator target selection and track-ID lock for camera_node (pure, unit-testable).

The operator's ROI (drawn in QGC) is used ONLY to choose which tracked person to follow.
After that the lock follows that ObjectTracker ID wherever it moves in the image, so the
target is not "lost" when the drone centres it, and a stranger walking through the original
ROI cannot steal the lock.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

TRACKED, NEW, LOST, REMOVED = 'TRACKED', 'NEW', 'LOST', 'REMOVED'
Roi = Tuple[float, float, float, float]


@dataclass
class Track:
    """One ObjectTracker tracklet; box is normalized with a top-left origin."""

    track_id: int
    status: str
    x: float
    y: float
    width: float
    height: float
    spatial_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    @property
    def center(self) -> Tuple[float, float]:
        return self.x + self.width / 2.0, self.y + self.height / 2.0


def parse_roi(values: Sequence[float]) -> Optional[Roi]:
    """Validate an operator ROI [x, y, w, h] (normalized, top-left); clip it to the image."""
    if len(values) < 4:
        return None
    x, y, w, h = (float(v) for v in values[:4])
    if not all(math.isfinite(v) for v in (x, y, w, h)) or w <= 0.0 or h <= 0.0:
        return None
    x1, y1 = max(0.0, x), max(0.0, y)
    x2, y2 = min(1.0, x + w), min(1.0, y + h)
    if x2 - x1 < 0.01 or y2 - y1 < 0.01:
        return None
    return x1, y1, x2 - x1, y2 - y1


def overlap_score(track: Track, roi: Roi) -> float:
    """Intersection over the smaller box: 1.0 when either box contains the other."""
    ix = min(track.x + track.width, roi[0] + roi[2]) - max(track.x, roi[0])
    iy = min(track.y + track.height, roi[1] + roi[3]) - max(track.y, roi[1])
    if ix <= 0.0 or iy <= 0.0:
        return 0.0
    smaller = min(track.width * track.height, roi[2] * roi[3])
    return 0.0 if smaller <= 0.0 else ix * iy / smaller


class TargetLock:
    """IDLE -> SEARCHING (ROI received) -> LOCKED (track ID) <-> LOST -> IDLE."""

    IDLE, SEARCHING, LOCKED, LOST = 'IDLE', 'SEARCHING', 'LOCKED', 'LOST'

    def __init__(self, search_timeout_s: float = 5.0, lost_timeout_s: float = 3.0,
                 min_overlap: float = 0.3, max_center_jump: float = 0.25,
                 max_depth_jump_m: float = 2.0):
        self.search_timeout_s = search_timeout_s
        self.lost_timeout_s = lost_timeout_s
        self.min_overlap = min_overlap
        self.max_center_jump = max_center_jump
        self.max_depth_jump_m = max_depth_jump_m
        self.clear()

    def clear(self) -> None:
        self.state = self.IDLE
        self.roi: Optional[Roi] = None
        self.locked_id: Optional[int] = None
        self.since = 0.0
        self.last_track: Optional[Track] = None
        self.last_seen = 0.0

    def select(self, roi: Roi, now: float) -> None:
        self.clear()
        self.state = self.SEARCHING
        self.roi = roi
        self.since = now

    def update(self, tracks: List[Track], now: float) -> Tuple[Optional[Track], Optional[str]]:
        """Return (locked track if currently TRACKED, event description or None)."""
        if self.state == self.SEARCHING:
            return self._search(tracks, now)
        if self.state in (self.LOCKED, self.LOST):
            return self._follow(tracks, now)
        return None, None

    def _search(self, tracks, now):
        roi_cx = self.roi[0] + self.roi[2] / 2.0
        roi_cy = self.roi[1] + self.roi[3] / 2.0
        candidates = []
        for track in tracks:
            if track.status != TRACKED:
                continue
            score = round(overlap_score(track, self.roi), 3)
            if score >= self.min_overlap:
                cx, cy = track.center
                candidates.append((score, -math.hypot(cx - roi_cx, cy - roi_cy), track))
        if candidates:
            _, _, best = max(candidates, key=lambda c: (c[0], c[1]))
            self.state = self.LOCKED
            self.locked_id = best.track_id
            self.last_track = best
            self.last_seen = now
            return best, f'locked onto person ID {best.track_id}'
        if now - self.since > self.search_timeout_s:
            self.clear()
            return None, 'no person found in the selected area'
        return None, None

    def _implausible_jump(self, track: Track, now: float) -> bool:
        """Detect the locked ID reappearing where that person cannot have moved (ID swap)."""
        last = self.last_track
        if last is None:
            return False
        elapsed = max(0.0, now - self.last_seen)
        (cx, cy), (lx, ly) = track.center, last.center
        if math.hypot(cx - lx, cy - ly) > self.max_center_jump + 0.5 * elapsed:
            return True
        z, last_z = track.spatial_mm[2], last.spatial_mm[2]
        if z > 0.0 and last_z > 0.0:
            return abs(z - last_z) / 1000.0 > self.max_depth_jump_m + 2.0 * elapsed
        return False

    def _follow(self, tracks, now):
        match = next((t for t in tracks if t.track_id == self.locked_id), None)
        if match is not None and match.status == TRACKED:
            if not self._implausible_jump(match, now):
                event = None
                if self.state == self.LOST:
                    event = f'person ID {self.locked_id} reacquired'
                self.state = self.LOCKED
                self.last_track = match
                self.last_seen = now
                return match, event
            if self.state == self.LOCKED:
                self.state = self.LOST
                self.since = now
                return None, f'person ID {self.locked_id} jumped (possible ID swap) - holding'
            match = None
        if self.state == self.LOCKED:
            self.state = self.LOST
            self.since = now
            return None, f'person ID {self.locked_id} lost'
        if (match is not None and match.status == REMOVED) or (
                now - self.since > self.lost_timeout_s):
            lost_id = self.locked_id
            self.clear()
            return None, f'gave up on person ID {lost_id}; select the target again'
        return None, None
