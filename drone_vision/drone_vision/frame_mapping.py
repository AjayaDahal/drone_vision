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
Coordinate mapping between the detector's field of view and the video stream (pure, tested).

The detector input (e.g. 512x384, 4:3) and the streamed video (e.g. 1280x720, 16:9) come
from the same camera with DepthAI's default CROP resize, so the wider-aspect output is a
centred crop of the other. Measured on the OAK-D: the 16:9 stream covers exactly
y = 0.125..0.875 of the 4:3 detector frame. Tracker boxes are normalized to the detector
frame; the operator draws on the video - both must be mapped before they are compared or drawn.
"""

from typing import Tuple

Box = Tuple[float, float, float, float]


class FrameMapping:

    def __init__(self, nn_width: int, nn_height: int, stream_width: int, stream_height: int):
        nn_aspect = nn_width / nn_height
        stream_aspect = stream_width / stream_height
        if stream_aspect >= nn_aspect:
            self.scale_x, self.scale_y = 1.0, nn_aspect / stream_aspect
        else:
            self.scale_x, self.scale_y = stream_aspect / nn_aspect, 1.0
        self.offset_x = (1.0 - self.scale_x) / 2.0
        self.offset_y = (1.0 - self.scale_y) / 2.0

    def nn_to_stream(self, box: Box) -> Box:
        x, y, w, h = box
        return ((x - self.offset_x) / self.scale_x, (y - self.offset_y) / self.scale_y,
                w / self.scale_x, h / self.scale_y)

    def stream_to_nn(self, box: Box) -> Box:
        x, y, w, h = box
        return (self.offset_x + x * self.scale_x, self.offset_y + y * self.scale_y,
                w * self.scale_x, h * self.scale_y)


def flip_box(box: Box) -> Box:
    """Rotate a normalized box by 180 degrees (camera mounted upside down)."""
    x, y, w, h = box
    return 1.0 - x - w, 1.0 - y - h, w, h


def flip_spatial(xyz: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Rotate an optical-frame point by 180 degrees about the optical axis."""
    x, y, z = xyz
    return -x, -y, z
