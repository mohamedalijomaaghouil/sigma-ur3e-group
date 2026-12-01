#!/usr/bin/env python3
"""
ur3e_object_servo_controller.py — Asservissement Visuel Eye-in-Hand 100 Hz (UR3e)
===================================================================================
Contrôleur d'asservissement visuel Eye-in-Hand temps réel (100 Hz) centré sur
un objet cible (Mire ArUco 6D, Forme géométrique OpenCV ou Détection YOLO).

Implémente et unifie les 3 lois de commande du Step 4 (Project-3A.pdf) :
  1. IBVS (Image-Based Visual Servoing) :
     - Mode 4 coins (L_s ∈ R^{8×6}) lorsque les 4 sommets sont disponibles (élimine
       le sous-espace nul en roulis/tangage caméra wx, wy), ou mode 1 point avec
       régulation douce d'assiette verticale.
  2. PBVS (Position-Based Visual Servoing) :
     - Erreur 3D métrique dans le repère caméra + régulation d'attitude (normale
       cible ou verticalité base_link) et orientation J6.
  3. HYBRID_25D (Asservissement Hybride 2.5D — Malis & Chaumette) :
     - Centrage 2D image (x_n, y_n) + profondeur logarithmique log(Z / Z*) +
       régulation 3D d'orientation θu.
"""

# ---------------------------------------------------------------------------------------------
# PROVENANCE (Taher branch, 30/11/2026): copied from origin/b0-b6-ur3e-jazzy-suite @ 7dec497
#   ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py (blob a492f6ed, last changed in 1282ec3)
# The IBVS / PBVS / HYBRID_25D laws, the camera Jacobian, the DLS solver and the velocity/acceleration
# supervision are the ORIGINAL ones. Corrections, all marked [C1]..[C6] / [COUPLED] (docs/PBVS_CONTROLLER.md):
#   [C1] ALIGNED also requires the tilt (marker normal vs optical axis) and, in PBVS, a METRIC lateral error.
#   [C2] Measurement freshness: the target timestamp is the IMAGE stamp; a target older than
#        max_target_age_s, or stamped in the future (clock mismatch), is treated as lost.
#   [C3] Joint-state freshness: joint_stamp older than max_joint_age_s -> controlled stop.
#   [C4] Stopping: controlled deceleration at the configured acceleration limit until zero (no forced
#        jump at a watchdog timeout); immediate zero only for an emergency stop / invalid joints.
#   [C6] PBVS desired pose: t* = (0, 0, desired_z_m), R* = diag(1, -1, -1) (checked by the adapter).
#   [C7] ALIGNED hysteresis (found in simulation): once ALIGNED, leave only when an error exceeds
#        realign_factor x its tolerance (noise at the tolerance edge caused start/stop chatter).
#   [C8] Joint limits: the original table limited wrist 3 (J6) to +-350 deg, but on the UR3e wrist 3 has no
#        position limit (ur_description config/ur3e/joint_limits.yaml: has_position_limits false); J6 = -500 deg
#        made every step SAFETY_LIMIT. J6 is now unlimited (None); the other (stricter) entries are unchanged.
#   [COUPLED] optional experimental PBVS law (pbvs_coupling=True): v = λ(t − t*) − λ t × θu, ω = −λ θu.
# Import path changed: ur3e_velocity.ur3e_kinematics -> ur3e_control.core.ur3e_kinematics.
# ---------------------------------------------------------------------------------------------
from __future__ import annotations

import csv
from dataclasses import dataclass, field
import math
import os
import sys
import time
from typing import Any, List, Optional, Tuple

import numpy as np

from ur3e_control.core.ur3e_kinematics import (
    OBJECT_SERVO_SAFE_LIMITS_DEG,
    compute_ur3e_camera_jacobian,
    wrap_angle_rad as _wrap_angle_rad,
)
from ur3e_geometry.transforms import matrix_to_rotvec

# [C6] Desired marker orientation in the camera frame for PBVS: marker x // camera x, marker y // -camera y,
# marker z (out of the marker) // -camera z: the camera looks straight at the marker, marker upright.
R_DESIRED_CAM_MARKER = np.diag([1.0, -1.0, -1.0])

# [C8] original table with J6 unlimited (None = no position limit)
SERVO_JOINT_LIMITS_DEG: List[Optional[Tuple[float, float]]] = list(OBJECT_SERVO_SAFE_LIMITS_DEG[:5]) + [None]


@dataclass
class ObjectTarget:
    """Cible visuelle unifiée pour l'asservissement objet (ArUco, Forme OpenCV ou YOLO)."""
    source: str                              # "aruco", "shape", "yolo"
    label: str                               # ex: "ArUco #582", "Circle Blue"
    center_px: Tuple[float, float]           # (u, v) sub-pixellique en pixels
    pos_cam_m: Tuple[float, float, float]    # (X, Y, Z) dans camera_color_optical_frame (m)
    orientation_deg: float = 0.0             # Orientation autour de l'axe optique Z_cam (deg)
    image_size: Tuple[int, int] = (640, 480) # (width, height)
    fx: float = 615.0
    fy: float = 615.0
    cx: float = 320.0
    cy: float = 240.0
    corners_px: Optional[List[Tuple[float, float]]] = None
    desired_corners_px: Optional[List[Tuple[float, float]]] = None
    rot_cam_target: Optional[np.ndarray] = None
    marker_size_m: float = 0.100
    timestamp: float = field(default_factory=time.time)


@dataclass
class ObjectServoStepResult:
    """Résultat d'une itération de l'asservissement visuel sur objet."""
    joint_velocities_rad_s: List[float]
    joint_speeds_deg_s: List[float]
    status: str                              # "TRACKING_IBVS", "TRACKING_PBVS", "TRACKING_HYBRID", "ALIGNED", ...
    mode: str                                # "IBVS", "PBVS", "HYBRID_25D"
    target_detected: bool
    target_label: str
    error_px: Tuple[float, float]            # (u - cx, v - cy) en pixels
    error_norm_px: float
    error_3d_m: Tuple[float, float, float]   # (X, Y, Z - Z*) en mètres
    error_yaw_deg: float
    camera_twist: List[float]                # [vx, vy, vz, wx, wy, wz] dans repère caméra
    dt: float
    error_tilt_deg: float = 0.0              # [C1] angle between the marker normal and the optical axis
    stop_reason: str = ""                    # [C2-C4] target_lost | target_stale | clock_mismatch | joints_stale


class ServoBenchmarkLogger:
    """Enregistreur CSV léger pour comparer IBVS, PBVS et Hybride 2.5D (Step 4)."""

    HEADER = [
        "t_s", "mode", "status", "eu_px", "ev_px", "err_norm_px",
        "X_cam_m", "Y_cam_m", "dZ_m", "yaw_deg",
        "cam_x_base_m", "cam_y_base_m", "cam_z_base_m",
        "dq1_deg_s", "dq2_deg_s", "dq3_deg_s", "dq4_deg_s", "dq5_deg_s", "dq6_deg_s",
    ]

    def __init__(self) -> None:
        self.rows: List[List[Any]] = []

    def record(
        self,
        t_s: float,
        res: ObjectServoStepResult,
        p_cam_base: Optional[np.ndarray] = None,
    ) -> None:
        pc = [0.0, 0.0, 0.0] if p_cam_base is None else [float(p_cam_base[0]), float(p_cam_base[1]), float(p_cam_base[2])]
        self.rows.append([
            round(float(t_s), 4),
            res.mode,
            res.status,
            round(res.error_px[0], 3),
            round(res.error_px[1], 3),
            round(res.error_norm_px, 3),
            round(res.error_3d_m[0], 5),
            round(res.error_3d_m[1], 5),
            round(res.error_3d_m[2], 5),
            round(res.error_yaw_deg, 3),
            round(pc[0], 5),
            round(pc[1], 5),
            round(pc[2], 5),
            *[round(float(s), 3) for s in res.joint_speeds_deg_s],
        ])

    def save_csv(self, path: str) -> None:
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(self.HEADER)
            w.writerows(self.rows)


def select_visual_target(
    vision_result: Any,
    target_mode: str = "auto",
    intrinsics: Optional[Any] = None,
) -> Optional[ObjectTarget]:
    """
    Extrait une ObjectTarget (avec coordonnées sub-pixelliques et 4 coins si disponibles)
    à partir d'un VisionFrameResult (ur3e_vision_pipeline).
    """
    if vision_result is None:
        return None

    fx = float(getattr(intrinsics, "fx", 615.0)) if intrinsics is not None else 615.0
    fy = float(getattr(intrinsics, "fy", 615.0)) if intrinsics is not None else 615.0
    cx = float(getattr(intrinsics, "cx", 320.0)) if intrinsics is not None else 320.0
    cy = float(getattr(intrinsics, "cy", 240.0)) if intrinsics is not None else 240.0
    w = int(getattr(intrinsics, "width", 640)) if intrinsics is not None else 640
    h = int(getattr(intrinsics, "height", 480)) if intrinsics is not None else 480

    arucos = getattr(vision_result, "arucos", None) or []
    shapes = getattr(vision_result, "shapes", None) or []

    if target_mode in ("auto", "aruco") and len(arucos) > 0:
        a = arucos[0]
        tvec_m = np.asarray(a.tvec_m, dtype=np.float64).ravel()
        yaw_deg = float(a.rpy_deg[2]) if hasattr(a, "rpy_deg") and len(a.rpy_deg) >= 3 else 0.0
        cf = getattr(a, "center_f_px", None) or a.center_px
        corners = None
        if getattr(a, "corners_px", None) is not None and np.asarray(a.corners_px).shape[0] >= 4:
            c_arr = np.asarray(a.corners_px, dtype=np.float64).reshape(-1, 2)[:4]
            corners = [(float(pt[0]), float(pt[1])) for pt in c_arr]
        rmat = getattr(a, "rmat", None)
        return ObjectTarget(
            source="aruco",
            label=f"ArUco #{a.marker_id}",
            center_px=(float(cf[0]), float(cf[1])),
            pos_cam_m=(float(tvec_m[0]), float(tvec_m[1]), float(tvec_m[2])),
            orientation_deg=yaw_deg,
            image_size=(w, h),
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            corners_px=corners,
            rot_cam_target=np.asarray(rmat, dtype=np.float64).copy() if rmat is not None else None,
            marker_size_m=float(getattr(a, "marker_size_m", 0.100)),
            timestamp=time.time(),
        )

    if target_mode in ("auto", "shape") and len(shapes) > 0:
        s = shapes[0]
        c3d = np.asarray(s.coord_3d_m, dtype=np.float64).ravel()
        cf = getattr(s, "center_f_px", None) or s.center_px
        corners = None
        box_pts = getattr(s, "box_points", None)
        if box_pts is not None and np.asarray(box_pts).shape[0] >= 4:
            b_arr = np.asarray(box_pts, dtype=np.float64).reshape(-1, 2)[:4]
            corners = [(float(pt[0]), float(pt[1])) for pt in b_arr]
        return ObjectTarget(
            source="shape",
            label=f"{s.shape_type} {s.color_name}",
            center_px=(float(cf[0]), float(cf[1])),
            pos_cam_m=(float(c3d[0]), float(c3d[1]), float(c3d[2])),
            orientation_deg=float(getattr(s, "orientation_deg", 0.0)),
            image_size=(w, h),
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            corners_px=corners,
            timestamp=time.time(),
        )

    return None


def _interaction_matrix_point(x_n: float, y_n: float, Z: float) -> np.ndarray:
    """Matrice d'interaction IBVS élémentaire L_s (2x6) pour un point normalisé (x_n, y_n) à profondeur Z."""
    return np.array([
        [-1.0 / Z, 0.0, x_n / Z, x_n * y_n, -(1.0 + x_n * x_n), y_n],
        [0.0, -1.0 / Z, y_n / Z, 1.0 + y_n * y_n, -x_n * y_n, -x_n],
    ], dtype=np.float64)


class UR3eObjectVisualServoController:
    """
    Contrôleur d'asservissement visuel Eye-in-Hand sur objet (IBVS / PBVS / Hybride 2.5D).
    Calcule à 100 Hz les vitesses articulaires sécurisées dq (rad/s) pour /forward_velocity_controller/commands.
    """

    VALID_MODES = ("IBVS", "PBVS", "HYBRID_25D")

    def __init__(
        self,
        mode: str = "IBVS",
        gain: float = 0.80,
        desired_z_m: float = 0.35,
        control_depth: bool = False,
        control_yaw: bool = True,
        max_joint_speed_deg_s: float = 12.0,
        max_joint_accel_deg_s2: float = 25.0,
        damping_dls: float = 0.045,
        deadband_px: float = 4.0,
        deadband_z_m: float = 0.008,
        deadband_yaw_deg: float = 2.5,
        watchdog_timeout_s: float = 0.30,
        joint_limits_deg: Optional[List[Tuple[float, float]]] = None,
        deadband_xy_m: float = 0.003,        # [C1] PBVS lateral tolerance (metric)
        deadband_tilt_deg: float = 1.5,      # [C1] tilt tolerance (all modes, when the target rotation is known)
        max_target_age_s: float = 0.10,      # [C2] older target = lost
        max_joint_age_s: float = 0.05,       # [C3] older joint state = controlled stop
        clock_tolerance_s: float = 0.02,     # [C2/C3] stamps further in the future = clock mismatch
        pbvs_coupling: bool = False,         # [COUPLED] experimental PBVS law (simulation comparison)
        realign_factor: float = 2.0,         # [C7] hysteresis; 1.0 = original behaviour
    ):
        self.mode: str = mode if mode in self.VALID_MODES else "IBVS"
        self.gain: float = float(gain)
        self.desired_z_m: float = max(0.15, float(desired_z_m))
        self.control_depth: bool = bool(control_depth)
        self.control_yaw: bool = bool(control_yaw)
        self.max_joint_speed_deg_s: float = float(max_joint_speed_deg_s)
        self.max_joint_accel_deg_s2: float = float(max_joint_accel_deg_s2)
        self.damping_dls: float = float(damping_dls)
        self.deadband_px: float = float(deadband_px)
        self.deadband_z_m: float = float(deadband_z_m)
        self.deadband_yaw_deg: float = float(deadband_yaw_deg)
        self.watchdog_timeout_s: float = float(watchdog_timeout_s)   # [C4] kept for API compatibility; no longer forces a jump
        self.deadband_xy_m: float = float(deadband_xy_m)
        self.deadband_tilt_deg: float = float(deadband_tilt_deg)
        self.max_target_age_s: float = float(max_target_age_s)
        self.max_joint_age_s: float = float(max_joint_age_s)
        self.clock_tolerance_s: float = float(clock_tolerance_s)
        self.pbvs_coupling: bool = bool(pbvs_coupling)
        self.realign_factor: float = max(1.0, float(realign_factor))
        self.aligned: bool = False                                    # [C7] hysteresis state
        self.joint_limits_deg: List[Tuple[float, float]] = (
            list(joint_limits_deg) if joint_limits_deg is not None else list(SERVO_JOINT_LIMITS_DEG)   # [C8]
        )

        self.dq_prev: np.ndarray = np.zeros(6, dtype=np.float64)
        self.last_step_time: float = 0.0
        self.last_target_time: float = 0.0
        self.is_stopped: bool = False

    def set_mode(self, mode: str) -> None:
        if mode in self.VALID_MODES:
            self.mode = mode

    def emergency_stop(self) -> None:
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.is_stopped = True

    def reset_stop(self) -> None:
        self.is_stopped = False
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.last_step_time = 0.0
        self.last_target_time = 0.0

    def reset(self) -> None:
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.last_step_time = 0.0
        self.last_target_time = 0.0

    def _dls_pinv(self, J: np.ndarray, damping: Optional[float] = None) -> np.ndarray:
        """Pseudo-inverse amortie (Damped Least Squares) adaptée aux systèmes sur- et sous-contraints."""
        rows, cols = J.shape
        d = self.damping_dls if damping is None else float(damping)
        mu2 = d * d
        if rows <= cols:
            return J.T @ np.linalg.inv(J @ J.T + mu2 * np.eye(rows, dtype=np.float64))
        return np.linalg.inv(J.T @ J + mu2 * np.eye(cols, dtype=np.float64)) @ J.T

    def _apply_velocity_safety(
        self,
        dq_desired: np.ndarray,
        current_joints_rad: np.ndarray,
        dt: float,
    ) -> Tuple[np.ndarray, bool]:
        """Applique clamping vitesse, rampe d'accélération et butées logicielles UR3e."""
        if not np.all(np.isfinite(dq_desired)):
            dq_desired = np.zeros(6, dtype=np.float64)

        max_speed_rad = math.radians(max(1.0, min(25.0, self.max_joint_speed_deg_s)))
        max_accel_rad = math.radians(max(5.0, min(60.0, self.max_joint_accel_deg_s2)))

        max_abs = float(np.max(np.abs(dq_desired)))
        if max_abs > max_speed_rad and max_abs > 1e-9:
            dq_clamped = dq_desired * (max_speed_rad / max_abs)
        else:
            dq_clamped = dq_desired.copy()

        max_delta = max_accel_rad * dt
        delta = np.clip(dq_clamped - self.dq_prev, -max_delta, max_delta)
        dq_smooth = self.dq_prev + delta

        hit_limit = False
        for i in range(6):
            if self.joint_limits_deg[i] is None:                      # [C8] no position limit (UR3e wrist 3)
                continue
            lo_rad = math.radians(self.joint_limits_deg[i][0])
            hi_rad = math.radians(self.joint_limits_deg[i][1])
            q_next = current_joints_rad[i] + dq_smooth[i] * dt
            if q_next < lo_rad and dq_smooth[i] < 0.0:
                dq_smooth[i] = 0.0
                hit_limit = True
            elif q_next > hi_rad and dq_smooth[i] > 0.0:
                dq_smooth[i] = 0.0
                hit_limit = True

        self.dq_prev = dq_smooth.copy()
        return dq_smooth, hit_limit

    @staticmethod
    def _camera_attitude_error(R_base_cam: np.ndarray, rot_cam_target: Optional[np.ndarray]) -> Tuple[float, float]:
        """
        Calcule l'erreur d'assiette (ex_rot, ey_rot) dans le repère caméra pour maintenir
        l'axe optique perpendiculaire à la cible (si rot_cam_target connu) ou vertical vers le bas.
        """
        z_cam = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        if rot_cam_target is not None:
            # La normale +Z d'un marqueur ArUco pointe hors du marqueur vers la caméra : cible alignée => R_cam_obj[:,2] = [0,0,-1]
            z_des = -np.asarray(rot_cam_target, dtype=np.float64)[:, 2]
            if float(z_des[2]) < 0.0:
                z_des = -z_des
        else:
            # Verticale descendante [0, 0, -1] exprimée dans camera_color_optical_frame
            z_des = R_base_cam.T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
        n_z = float(np.linalg.norm(z_des))
        if n_z > 1e-6:
            z_des = z_des / n_z
        # Pour amener z_cam = [0,0,1] sur z_des : omega = lam * (z_cam x z_des), donc erreur e = -(z_cam x z_des)
        err_vec = -np.cross(z_cam, z_des)
        return float(err_vec[0]), float(err_vec[1])

    def compute_step(
        self,
        current_joints_rad: List[float],
        target: Optional[ObjectTarget],
        now: Optional[float] = None,
        joint_stamp: Optional[float] = None,
    ) -> ObjectServoStepResult:
        """Exécute un pas d'asservissement visuel (IBVS 4-coins / PBVS / HYBRID_25D) à 100 Hz.

        [C2/C3] `now`, `target.timestamp` (image stamp) and `joint_stamp` must be in the SAME clock
        (ROS time in the node, simulated time in simulation)."""
        t_now = time.time() if now is None else float(now)
        dt = 0.01 if self.last_step_time <= 0.0 else float(np.clip(t_now - self.last_step_time, 0.002, 0.10))
        self.last_step_time = t_now

        if len(current_joints_rad) != 6 or not all(math.isfinite(x) for x in current_joints_rad):
            self.dq_prev = np.zeros(6, dtype=np.float64)
            return ObjectServoStepResult(
                joint_velocities_rad_s=[0.0] * 6,
                joint_speeds_deg_s=[0.0] * 6,
                status="ESTOP",
                mode=self.mode,
                target_detected=False,
                target_label="INVALID_JOINTS",
                error_px=(0.0, 0.0),
                error_norm_px=0.0,
                error_3d_m=(0.0, 0.0, 0.0),
                error_yaw_deg=0.0,
                camera_twist=[0.0] * 6,
                dt=dt,
            )

        q_curr = np.asarray(current_joints_rad, dtype=np.float64)

        if self.is_stopped:
            self.dq_prev = np.zeros(6, dtype=np.float64)
            return ObjectServoStepResult(
                joint_velocities_rad_s=[0.0] * 6,
                joint_speeds_deg_s=[0.0] * 6,
                status="ESTOP",
                mode=self.mode,
                target_detected=False,
                target_label="ESTOP",
                error_px=(0.0, 0.0),
                error_norm_px=0.0,
                error_3d_m=(0.0, 0.0, 0.0),
                error_yaw_deg=0.0,
                camera_twist=[0.0] * 6,
                dt=dt,
            )

        # [C3] joint-state freshness (controlled stop, not an emergency: q is still the last known state)
        stop_reason = ""
        if joint_stamp is not None:
            if joint_stamp > t_now + self.clock_tolerance_s:
                stop_reason = "clock_mismatch"
            elif t_now - joint_stamp > self.max_joint_age_s:
                stop_reason = "joints_stale"
        # [C2] measurement freshness: the target stamp is the image stamp
        if not stop_reason and target is not None:
            if target.timestamp > t_now + self.clock_tolerance_s:
                stop_reason, target = "clock_mismatch", None
            elif t_now - target.timestamp > self.max_target_age_s:
                stop_reason, target = "target_stale", None
        if stop_reason == "" and target is None:
            stop_reason = "target_lost"

        target_valid = (not stop_reason) and target is not None and all(
            math.isfinite(v) for v in (
                target.center_px[0], target.center_px[1],
                target.pos_cam_m[0], target.pos_cam_m[1], target.pos_cam_m[2],
                target.orientation_deg,
            )
        )
        if target_valid:
            self.last_target_time = t_now
        else:
            # [C4] controlled stop: decelerate at the configured acceleration limit until zero; the time to
            # stop is bounded by max_joint_speed / max_joint_accel. No forced jump at a timeout.
            self.aligned = False                                      # [C7] re-verify with strict tolerances
            dq_zero, _ = self._apply_velocity_safety(np.zeros(6, dtype=np.float64), q_curr, dt)
            still_moving = float(np.max(np.abs(dq_zero))) > 1e-6
            status = "WATCHDOG_DECEL" if still_moving else "WATCHDOG_HOLD"
            if not still_moving:
                dq_zero = np.zeros(6, dtype=np.float64)
                self.dq_prev = dq_zero.copy()
            return ObjectServoStepResult(
                joint_velocities_rad_s=[float(v) for v in dq_zero],
                joint_speeds_deg_s=[float(math.degrees(v)) for v in dq_zero],
                status=status,
                mode=self.mode,
                target_detected=False,
                target_label="None",
                error_px=(0.0, 0.0),
                error_norm_px=0.0,
                error_3d_m=(0.0, 0.0, 0.0),
                error_yaw_deg=0.0,
                camera_twist=[0.0] * 6,
                dt=dt,
                stop_reason=stop_reason or "target_lost",
            )

        assert target is not None
        u, v = target.center_px
        eu_px = u - target.cx
        ev_px = v - target.cy
        err_norm_px = math.hypot(eu_px, ev_px)

        fx = max(100.0, target.fx)
        fy = max(100.0, target.fy)
        x_n = eu_px / fx
        y_n = ev_px / fy

        X_c, Y_c, Z_c = target.pos_cam_m
        Z_safe = max(0.15, Z_c)
        ez_m = Z_safe - self.desired_z_m
        yaw_err_rad = _wrap_angle_rad(math.radians(target.orientation_deg))
        yaw_err_deg = math.degrees(yaw_err_rad)

        _, R_base_cam, J_cam = compute_ur3e_camera_jacobian(current_joints_rad)
        ex_rot, ey_rot = self._camera_attitude_error(R_base_cam, target.rot_cam_target)

        use_4_corners = (
            self.mode == "IBVS"
            and target.corners_px is not None
            and len(target.corners_px) == 4
            and all(math.isfinite(c[0]) and math.isfinite(c[1]) for c in target.corners_px)
            and (target.desired_corners_px is not None or target.source == "aruco")
        )
        max_corner_err_px = 0.0
        pts_n: List[Tuple[float, float]] = []
        des_n: List[Tuple[float, float]] = []
        if use_4_corners:
            assert target.corners_px is not None
            pts_n = [((cu - target.cx) / fx, (cv - target.cy) / fy) for cu, cv in target.corners_px]
            if target.desired_corners_px is not None and len(target.desired_corners_px) == 4:
                des_n = [((du - target.cx) / fx, (dv - target.cy) / fy) for du, dv in target.desired_corners_px]
            else:
                if self.control_depth:
                    h_n = (0.5 * max(0.02, target.marker_size_m)) / self.desired_z_m
                else:
                    side_sum = sum(
                        math.hypot(pts_n[(k + 1) % 4][0] - pts_n[k][0], pts_n[(k + 1) % 4][1] - pts_n[k][1])
                        for k in range(4)
                    )
                    h_n = max(0.03, 0.125 * side_sum)
                des_base = [(-h_n, -h_n), (h_n, -h_n), (h_n, h_n), (-h_n, h_n)]
                if self.control_yaw:
                    des_n = des_base
                else:
                    ca, sa = math.cos(yaw_err_rad), math.sin(yaw_err_rad)
                    des_n = [(dx * ca - dy * sa, dx * sa + dy * ca) for dx, dy in des_base]
            max_corner_err_px = max(
                math.hypot((pts_n[k][0] - des_n[k][0]) * fx, (pts_n[k][1] - des_n[k][1]) * fy)
                for k in range(4)
            )

        # [C1] tilt = angle between the marker normal and the optical axis (|e_rot| = sin(tilt));
        # PBVS uses a metric lateral criterion instead of the pixel one.
        tilt_deg = (math.degrees(math.asin(min(1.0, math.hypot(ex_rot, ey_rot))))
                    if target.rot_cam_target is not None else 0.0)
        hs = self.realign_factor if self.aligned else 1.0             # [C7] hysteresis scale
        tilt_aligned = target.rot_cam_target is None or tilt_deg <= hs * self.deadband_tilt_deg
        if self.mode == "PBVS":
            xy_aligned = math.hypot(X_c, Y_c) <= hs * self.deadband_xy_m
        else:
            xy_aligned = err_norm_px <= hs * self.deadband_px
        z_aligned = (not self.control_depth) or (abs(ez_m) <= hs * self.deadband_z_m)
        yaw_aligned = (not self.control_yaw) or (abs(yaw_err_deg) <= hs * self.deadband_yaw_deg)
        corners_aligned = (not use_4_corners) or (
            max_corner_err_px <= hs * max(2.2, 1.15 * self.deadband_px)
            and math.hypot(ex_rot, ey_rot) <= 0.025
        )

        self.aligned = bool(xy_aligned and z_aligned and yaw_aligned and corners_aligned and tilt_aligned)
        if self.aligned:
            dq_stop, _ = self._apply_velocity_safety(np.zeros(6, dtype=np.float64), q_curr, dt)
            return ObjectServoStepResult(
                joint_velocities_rad_s=[float(val) for val in dq_stop],
                joint_speeds_deg_s=[float(math.degrees(val)) for val in dq_stop],
                status="ALIGNED",
                mode=self.mode,
                target_detected=True,
                target_label=target.label,
                error_px=(eu_px, ev_px),
                error_norm_px=err_norm_px,
                error_3d_m=(X_c, Y_c, ez_m),
                error_yaw_deg=yaw_err_deg,
                camera_twist=[0.0] * 6,
                dt=dt,
                error_tilt_deg=tilt_deg,
            )

        lam = max(0.05, min(3.0, self.gain))
        cam_twist = np.zeros(6, dtype=np.float64)

        if self.mode == "IBVS":
            # --- Loi 1 : IBVS (4 coins empilés R^{8x6} si disponibles, sinon 1 point + régulation attitude) ---
            if use_4_corners:
                L_rows: List[np.ndarray] = []
                e_vals: List[float] = []
                for k in range(4):
                    xk, yk = pts_n[k]
                    dxk, dyk = des_n[k]
                    L_rows.append(_interaction_matrix_point(xk, yk, Z_safe))
                    e_vals.extend([xk - dxk, yk - dyk])
                L_s = np.vstack(L_rows)
                e = np.asarray(e_vals, dtype=np.float64)
            else:
                rows_L = [
                    _interaction_matrix_point(x_n, y_n, Z_safe)[0].tolist(),
                    _interaction_matrix_point(x_n, y_n, Z_safe)[1].tolist(),
                    # Régulation douce d'assiette caméra (supprime le sous-espace nul wx, wy)
                    [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                ]
                err_vec = [x_n, y_n, 0.55 * ex_rot, 0.55 * ey_rot]
                if self.control_depth:
                    rows_L.append([0.0, 0.0, -1.0, -Y_c, X_c, 0.0])
                    err_vec.append(ez_m)
                if self.control_yaw:
                    rows_L.append([0.0, 0.0, 0.0, 0.0, 0.0, -1.0])
                    err_vec.append(yaw_err_rad)
                L_s = np.asarray(rows_L, dtype=np.float64)
                e = np.asarray(err_vec, dtype=np.float64)

            J_task = L_s @ J_cam
            # En IBVS 4 coins, les modes de courbure perspective (wx, wy) ont des valeurs
            # singulières d'ordre ~h_n^2 (~0.025) : un amortissement adapté (<= 0.012) évite
            # de bloquer la correction d'assiette tout en restant borné par _apply_velocity_safety.
            damp_use = min(self.damping_dls, 0.012) if use_4_corners else self.damping_dls
            dq_des = -lam * (self._dls_pinv(J_task, damping=damp_use) @ e)
            cam_twist = J_cam @ dq_des
            active_status = "TRACKING_IBVS"

        elif self.mode == "PBVS":
            # --- Loi 2 : PBVS (Position 3D caméra + régulation d'assiette + yaw) ---
            vx = lam * X_c
            vy = lam * Y_c
            vz = (lam * ez_m) if self.control_depth else 0.0
            wx = -lam * ex_rot
            wy = -lam * ey_rot
            wz = (lam * yaw_err_rad) if self.control_yaw else 0.0
            cam_twist = np.array([vx, vy, vz, wx, wy, wz], dtype=np.float64)
            if self.pbvs_coupling and target.rot_cam_target is not None:
                # [COUPLED] textbook PBVS (Chaumette & Hutchinson 2006, e = (c_t_o − c*_t_o, θu)):
                # θu of c*R_c = R* Rᵀ, v = λ(t − t*) − λ t × θu, ω = −λ θu. For a still marker this gives
                # dt/dt = −λ(t − t*): the marker centre moves on a straight line in the camera frame.
                t_vec = np.array([X_c, Y_c, Z_c], dtype=np.float64)
                t_des = np.array([0.0, 0.0, self.desired_z_m if self.control_depth else Z_c], dtype=np.float64)
                theta_u = matrix_to_rotvec(R_DESIRED_CAM_MARKER @ np.asarray(target.rot_cam_target).T)
                cam_twist = np.concatenate([lam * (t_vec - t_des) - lam * np.cross(t_vec, theta_u), -lam * theta_u])
            dq_des = self._dls_pinv(J_cam) @ cam_twist
            active_status = "TRACKING_PBVS"

        else:
            # --- Loi 3 : HYBRID_25D (Centrage 2D + log(Z/Z*) + régulation 3D θu) ---
            rows_L = [
                _interaction_matrix_point(x_n, y_n, Z_safe)[0].tolist(),
                _interaction_matrix_point(x_n, y_n, Z_safe)[1].tolist(),
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            ]
            err_vec = [x_n, y_n, 0.65 * ex_rot, 0.65 * ey_rot]
            if self.control_depth:
                rows_L.append([0.0, 0.0, -1.0 / Z_safe, 0.0, 0.0, 0.0])
                err_vec.append(math.log(Z_safe / self.desired_z_m))
            if self.control_yaw:
                rows_L.append([0.0, 0.0, 0.0, 0.0, 0.0, -1.0])
                err_vec.append(yaw_err_rad)

            L_25d = np.asarray(rows_L, dtype=np.float64)
            e_25d = np.asarray(err_vec, dtype=np.float64)
            J_task = L_25d @ J_cam
            dq_des = -lam * (self._dls_pinv(J_task) @ e_25d)
            cam_twist = J_cam @ dq_des
            active_status = "TRACKING_HYBRID"

        dq_safe, hit_limit = self._apply_velocity_safety(dq_des, q_curr, dt)
        status = "SAFETY_LIMIT" if hit_limit else active_status

        return ObjectServoStepResult(
            joint_velocities_rad_s=[float(val) for val in dq_safe],
            joint_speeds_deg_s=[float(math.degrees(val)) for val in dq_safe],
            status=status,
            mode=self.mode,
            target_detected=True,
            target_label=target.label,
            error_px=(eu_px, ev_px),
            error_norm_px=err_norm_px,
            error_3d_m=(X_c, Y_c, ez_m),
            error_yaw_deg=yaw_err_deg,
            camera_twist=[float(val) for val in cam_twist],
            dt=dt,
            error_tilt_deg=tilt_deg,
        )
