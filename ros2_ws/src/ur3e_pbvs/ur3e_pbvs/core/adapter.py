"""Glue between our perception front end (ur3e_pose_estimation) and the imported controller.

- MeasurementBuffer: latest valid marker pose with its IMAGE stamp. An explicit invalid status for the
  same or a newer image drops the pose IMMEDIATELY (no waiting for the staleness timeout), and a late
  pose older than that invalidation is ignored. Used identically by the simulation and the ROS node.
- target_from_pose: T_cam_marker (+ intrinsics) -> ObjectTarget (centre/corners projected, yaw for display
  and for the original law, rotation, image stamp).
- desired_depth_from_pose: [C6] accepts only the canonical PBVS desired pose t* = (0, 0, z*),
  R* = diag(1, -1, -1) and returns z*.
All times are in ONE clock (ROS time in the node, simulated time in simulation).
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from ur3e_geometry.transforms import angle_between
from ur3e_pbvs.core.object_servo_controller import R_DESIRED_CAM_MARKER, ObjectTarget


class MeasurementBuffer:
    def __init__(self) -> None:
        self.T: Optional[np.ndarray] = None
        self.stamp: Optional[float] = None
        self.invalid_stamp: float = -math.inf
        self.last_reason: str = 'no_measurement'

    def on_pose(self, T_cam_marker: np.ndarray, stamp: float) -> None:
        if stamp <= self.invalid_stamp or (self.stamp is not None and stamp < self.stamp):
            return                                   # older than an invalidation or than the current pose
        self.T, self.stamp, self.last_reason = np.asarray(T_cam_marker, float), float(stamp), ''

    def on_status(self, valid: bool, stamp: float, reason: str = 'target_invalid') -> None:
        if valid:
            return
        self.invalid_stamp = max(self.invalid_stamp, float(stamp))
        if self.stamp is None or self.stamp <= stamp:
            self.T, self.stamp, self.last_reason = None, None, reason or 'target_invalid'

    def latest(self) -> Tuple[Optional[np.ndarray], Optional[float]]:
        return self.T, self.stamp


def project(K: np.ndarray, p_cam: np.ndarray) -> Tuple[float, float]:
    return (float(K[0, 0] * p_cam[0] / p_cam[2] + K[0, 2]), float(K[1, 1] * p_cam[1] / p_cam[2] + K[1, 2]))


def target_from_pose(T_cam_marker: np.ndarray, stamp: float, K: np.ndarray, image_size=(640, 480),
                     marker_side_m: float = 0.035, label: str = 'ArUco #0') -> ObjectTarget:
    R, t = T_cam_marker[:3, :3], T_cam_marker[:3, 3]
    h = marker_side_m / 2
    corners_m = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])     # OpenCV ArUco corner order
    corners_px = [project(K, R @ c + t) for c in corners_m]
    return ObjectTarget(
        source='aruco', label=label, center_px=project(K, t), pos_cam_m=(float(t[0]), float(t[1]), float(t[2])),
        orientation_deg=math.degrees(math.atan2(R[1, 0], R[0, 0])),   # yaw, as in the teammate's benchmark
        image_size=tuple(image_size), fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
        corners_px=corners_px, rot_cam_target=R.copy(), marker_size_m=marker_side_m, timestamp=float(stamp))


def desired_depth_from_pose(T_camdes_marker: np.ndarray, tol_m: float = 1e-4, tol_deg: float = 0.1) -> float:
    t, R = T_camdes_marker[:3, 3], T_camdes_marker[:3, :3]
    rot_err = math.degrees(angle_between(R, R_DESIRED_CAM_MARKER))
    if abs(t[0]) > tol_m or abs(t[1]) > tol_m or t[2] <= 0.0 or rot_err > tol_deg:
        raise ValueError(f'PBVS accepts only t* = (0, 0, z*) and R* = diag(1, -1, -1) for now; got t = {t}, '
                         f'rotation {rot_err:.2f} deg from R*')
    return float(t[2])
