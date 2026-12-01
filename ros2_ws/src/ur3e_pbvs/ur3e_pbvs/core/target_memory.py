"""Last-seen target memory (pure, unit-tested, no ROS).

When the marker is not visible, PBVS keeps servoing on the LAST measured pose, assumed STATIC in the robot base
frame: T_base_marker = T_base_cam(q at the measurement) · T_cam_marker. While hidden, the camera-relative target is
predicted from the current joints: T_cam_marker = T_base_cam(q now)^-1 · T_base_marker. When the marker is seen
again, the fresh measurement replaces the memory at once. Beyond max_blind_s without a measurement there is no
prediction (the controller then stops as for a lost target).
"""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np


def _inv(T: np.ndarray) -> np.ndarray:
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


class TargetMemory:
    def __init__(self, max_blind_s: float):
        self.max_blind_s = float(max_blind_s)
        self.T_base_marker: Optional[np.ndarray] = None
        self.t_seen: Optional[float] = None

    def remember(self, T_cam_marker: np.ndarray, T_base_cam: np.ndarray, t_seen: float) -> None:
        self.T_base_marker = np.asarray(T_base_cam, float) @ np.asarray(T_cam_marker, float)
        self.t_seen = float(t_seen)

    def clear(self) -> None:
        self.T_base_marker, self.t_seen = None, None

    def blind_s(self, now: float) -> Optional[float]:
        return None if self.t_seen is None else float(now) - self.t_seen

    def predict(self, T_base_cam_now: np.ndarray, now: float) -> Tuple[Optional[np.ndarray], str]:
        """(T_cam_marker predicted, '') or (None, reason)."""
        if self.T_base_marker is None:
            return None, 'never_seen'
        if float(now) - self.t_seen > self.max_blind_s:
            return None, 'blind_too_long'
        return _inv(np.asarray(T_base_cam_now, float)) @ self.T_base_marker, ''
