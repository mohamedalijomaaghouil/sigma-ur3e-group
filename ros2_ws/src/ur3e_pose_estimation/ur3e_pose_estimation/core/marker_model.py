"""Square marker model and frame convention.

Marker frame `aruco_marker` (M):
- origin at the centre of the marker's black square;
- x from corner 0 towards corner 1 (to the right when the marker is read upright);
- y from corner 3 towards corner 0 (up when read upright);
- z = x × y, out of the printed face, towards a camera that sees the marker.

Corner order (OpenCV ArUco, `ur3e_perception.core.detection.ARUCO_CORNER_NAMES`) and 3D coordinates,
with L the side of the black square (outer edge of the black border) in metres:

    c0 top_left     (−L/2, +L/2, 0)
    c1 top_right    (+L/2, +L/2, 0)
    c2 bottom_right (+L/2, −L/2, 0)
    c3 bottom_left  (−L/2, −L/2, 0)

This is exactly the order SOLVEPNP_IPPE_SQUARE requires. PnP returns T_cam_marker (pose of M in the
camera optical frame; p_cam = T_cam_marker · p_M).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class MarkerModel:
    side_m: float          # physical side of the black square [m]; must be measured, never assumed
    dictionary: str = 'DICT_4X4_50'
    marker_id: int = 0

    def __post_init__(self):
        if not np.isfinite(self.side_m) or self.side_m <= 0:
            raise ValueError('marker side length is not set: measure the black square and set marker_side_m [m]')

    @property
    def object_points(self) -> np.ndarray:
        h = self.side_m / 2.0
        return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])

    def outline(self, scale: float = 1.0) -> np.ndarray:
        return self.object_points * scale
