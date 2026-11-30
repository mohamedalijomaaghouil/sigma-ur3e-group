#!/usr/bin/env python3
"""
ur3e_hand_servo.py — Contrôleur d'Asservissement Visuel par Suivi de Main (Eye-in-Hand)
========================================================================================
Module de contrôle cinématique différentiel de suivi gestuel (J1 Pan, J2 Épaule, J3 Coude, J6 Roulis)
avec compensation d'ego-motion caméra et sécurité temps réel à 100 Hz.
"""

from __future__ import annotations

import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Any, List, Optional, Tuple

import numpy as np

try:
    from ur3e_velocity.ur3e_kinematics import (
        DEFAULT_SAFE_LIMITS_DEG,
        compute_ur3e_fk_and_jacobian,
        compute_ur3e_image_jacobian,
    )
except ImportError:
    _VEL_PKG = os.path.abspath(
        os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "ur3e_velocity")
    )
    if _VEL_PKG not in sys.path:
        sys.path.insert(0, _VEL_PKG)
    from ur3e_velocity.ur3e_kinematics import (
        DEFAULT_SAFE_LIMITS_DEG,
        compute_ur3e_fk_and_jacobian,
        compute_ur3e_image_jacobian,
    )


@dataclass
class ServoStepResult:
    """Résultat complet d'une itération d'asservissement visuel de la main."""
    target_joints_rad: List[float]
    target_joints_deg: List[float]
    joint_velocities_rad_s: List[float]
    joint_deltas_deg: List[float]
    joint_speeds_deg_s: List[float]
    status: str  # "TRACKING_ACTIVE", "ALIGNED", "WATCHDOG_HOLD", "WATCHDOG_DECEL", "SAFETY_LIMIT", "ESTOP"
    hand_detected: bool
    hand_incline_deg: float
    hand_tilt_deg: float
    hand_roll_deg: float
    hand_pan_deg: float
    dt: float
    hand_world_pos_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    hand_stationary: bool = False
    camera_centered: bool = False


class UR3eHandVisualServoController:
    """
    Contrôleur d'asservissement visuel Eye-in-Hand (UR3e + RealSense D435) sur la main :
      - Compensation cinématique de l'ego-motion caméra.
      - Centrage optique automatique sur la paume via la Jacobienne d'image.
      - Répartition coordonnée Épaule (J2) / Coude (J3) + Pan (J1) + Roulis (J6).
      - Clamping vitesse/accélération, zone morte C0, watchdog et butées logicielles.
    """

    def __init__(
        self,
        gain: float = 1.15,
        max_joint_speed_deg_s: float = 18.0,
        max_joint_accel_deg_s2: float = 35.0,
        deadband_deg: float = 3.5,
        mapping_mode: str = "shoulder_elbow_50_50",
        incline_source: str = "tilt_and_roll",
        watchdog_timeout_s: float = 0.25,
        joint_limits_deg: Optional[List[Tuple[float, float]]] = None,
        ego_motion_compensation: bool = False,
        auto_center_camera: bool = False,
    ):
        self.gain: float = float(gain)
        self.max_joint_speed_deg_s: float = float(max_joint_speed_deg_s)
        self.max_joint_accel_deg_s2: float = float(max_joint_accel_deg_s2)
        self.deadband_deg: float = float(deadband_deg)
        self.mapping_mode: str = mapping_mode
        self.incline_source: str = incline_source
        self.watchdog_timeout_s: float = float(watchdog_timeout_s)
        self.joint_limits_deg: List[Tuple[float, float]] = (
            list(joint_limits_deg) if joint_limits_deg is not None else list(DEFAULT_SAFE_LIMITS_DEG)
        )
        self.ego_motion_compensation: bool = bool(ego_motion_compensation)
        self.auto_center_camera: bool = bool(auto_center_camera)

        self.invert_pan: bool = False
        self.invert_shoulder: bool = False
        self.invert_elbow: bool = False
        self.invert_roll: bool = False

        self.dq_prev: np.ndarray = np.zeros(6, dtype=np.float64)
        self.last_step_time: float = 0.0
        self.last_hand_time: float = 0.0
        self.is_stopped: bool = False

        self.alpha_smooth: float = 0.35
        self.smooth_pan_deg: float = 0.0
        self.smooth_tilt_deg: float = 0.0
        self.smooth_roll_deg: float = 0.0
        self.smooth_pitch_deg: float = 0.0

        self.q_prev_actual: Optional[np.ndarray] = None
        self.prev_raw_pan_deg: Optional[float] = None
        self.prev_raw_tilt_deg: Optional[float] = None
        self.prev_raw_roll_deg: Optional[float] = None
        self.roll_ref_deg: float = 0.0
        self.is_centered_lock: bool = False
        self.hand_is_stationary: bool = False
        self.stillness_time_s: float = 0.0
        self.hand_world_pos_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.prev_hand_world_pos: Optional[np.ndarray] = None

    def emergency_stop(self):
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.is_stopped = True

    def reset_stop(self):
        self.is_stopped = False
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.last_step_time = 0.0
        self.last_hand_time = 0.0
        self.q_prev_actual = None
        self.prev_raw_pan_deg = None
        self.prev_raw_tilt_deg = None
        self.prev_raw_roll_deg = None
        self.is_centered_lock = False
        self.hand_is_stationary = False
        self.stillness_time_s = 0.0
        self.prev_hand_world_pos = None

    def reset(self):
        self.dq_prev = np.zeros(6, dtype=np.float64)
        self.last_step_time = 0.0
        self.last_hand_time = 0.0
        self.smooth_pan_deg = 0.0
        self.smooth_tilt_deg = 0.0
        self.smooth_roll_deg = 0.0
        self.smooth_pitch_deg = 0.0
        self.q_prev_actual = None
        self.prev_raw_pan_deg = None
        self.prev_raw_tilt_deg = None
        self.prev_raw_roll_deg = None
        self.roll_ref_deg = 0.0
        self.is_centered_lock = False
        self.hand_is_stationary = False
        self.stillness_time_s = 0.0
        self.hand_world_pos_m = (0.0, 0.0, 0.0)
        self.prev_hand_world_pos = None
        self.is_stopped = False

    @staticmethod
    def soft_deadband(val: float, thresh: float) -> float:
        if abs(val) <= thresh:
            return 0.0
        return val - math.copysign(thresh, val)

    def _get_mapping_weights(self) -> Tuple[float, float]:
        mode = self.mapping_mode.lower()
        if "70_30" in mode or ("prioritaire" in mode and ("epaule" in mode or "épaule" in mode)):
            return (0.70, 0.30)
        if "30_70" in mode or ("prioritaire" in mode and "coude" in mode):
            return (0.30, 0.70)
        if "shoulder_only" in mode or ("seule" in mode and ("epaule" in mode or "épaule" in mode)):
            return (1.00, 0.00)
        if "elbow_only" in mode or ("seul" in mode and "coude" in mode):
            return (0.00, 1.00)
        return (0.50, 0.50)

    def compute_incline_angle(self, tilt_deg: float, roll_deg: float, pitch_deg: float = 0.0) -> Tuple[float, float]:
        src = self.incline_source.lower()
        eff_tilt = self.soft_deadband(tilt_deg, self.deadband_deg)
        eff_roll = self.soft_deadband(roll_deg, self.deadband_deg * 1.10)
        eff_pitch = self.soft_deadband(pitch_deg, self.deadband_deg)

        if "pitch_only" in src or src == "pitch" or ("tangage" in src and "3d" in src):
            return pitch_deg, eff_pitch
        if "pitch_and_roll" in src or ("pitch" in src and "roll" in src):
            return pitch_deg + 0.50 * roll_deg, eff_pitch + 0.50 * eff_roll
        if "tilt_only" in src or src == "tilt":
            return tilt_deg, eff_tilt
        if "roll_only" in src or src == "roll":
            return roll_deg, eff_roll
        return tilt_deg + 0.50 * roll_deg, eff_tilt + 0.50 * eff_roll

    def step(
        self,
        hand_result: Optional[Any],
        current_joints_rad: List[float],
        now: Optional[float] = None,
        dt: Optional[float] = None,
        R_tool0_cam: Optional[np.ndarray] = None,
        actual_joints_rad: Optional[List[float]] = None,
    ) -> ServoStepResult:
        if now is None:
            now = time.time()

        if self.last_step_time <= 0.0:
            dt_act = 0.065 if dt is None else dt
        else:
            dt_raw = now - self.last_step_time
            dt_act = dt if dt is not None else min(0.20, max(0.01, dt_raw))
        self.last_step_time = now

        if len(current_joints_rad) != 6:
            q_list = list(current_joints_rad)[:6]
            while len(q_list) < 6:
                q_list.append(0.0)
            q_curr = np.array(q_list, dtype=np.float64)
        else:
            q_curr = np.array(current_joints_rad, dtype=np.float64)

        if actual_joints_rad is not None and len(actual_joints_rad) >= 6:
            q_actual = np.array(actual_joints_rad[:6], dtype=np.float64)
        else:
            q_actual = q_curr.copy()

        if self.is_stopped:
            self.dq_prev = np.zeros(6, dtype=np.float64)
            return ServoStepResult(
                target_joints_rad=q_curr.tolist(),
                target_joints_deg=[math.degrees(v) for v in q_curr],
                joint_velocities_rad_s=[0.0] * 6,
                joint_deltas_deg=[0.0] * 6,
                joint_speeds_deg_s=[0.0] * 6,
                status="ESTOP",
                hand_detected=False,
                hand_incline_deg=0.0,
                hand_tilt_deg=0.0,
                hand_roll_deg=0.0,
                hand_pan_deg=0.0,
                dt=dt_act,
                hand_world_pos_m=self.hand_world_pos_m,
            )

        hand_valid = hand_result is not None and bool(getattr(hand_result, "detected", False))
        if not hand_valid:
            time_since_hand = (now - self.last_hand_time) if self.last_hand_time > 0.0 else 999.0
            max_step = math.radians(self.max_joint_accel_deg_s2) * dt_act
            dq_brake = np.zeros(6, dtype=np.float64)
            for i in range(6):
                prev_v = self.dq_prev[i]
                dq_brake[i] = (prev_v - math.copysign(max_step, prev_v)) if abs(prev_v) > max_step else 0.0
            self.dq_prev = dq_brake.copy()
            self.q_prev_actual = q_actual.copy()
            self.prev_raw_pan_deg = None
            self.prev_raw_tilt_deg = None
            self.prev_raw_roll_deg = None
            self.is_centered_lock = False
            self.hand_is_stationary = False
            self.stillness_time_s = 0.0

            q_next = q_curr + dq_brake * dt_act
            for i in range(6):
                q_next[i] = float(np.clip(
                    q_next[i],
                    math.radians(self.joint_limits_deg[i][0]),
                    math.radians(self.joint_limits_deg[i][1]),
                ))

            status = "WATCHDOG_HOLD" if time_since_hand > self.watchdog_timeout_s else "WATCHDOG_DECEL"
            return ServoStepResult(
                target_joints_rad=q_next.tolist(),
                target_joints_deg=[math.degrees(v) for v in q_next],
                joint_velocities_rad_s=dq_brake.tolist(),
                joint_deltas_deg=[math.degrees(v * dt_act) for v in dq_brake],
                joint_speeds_deg_s=[math.degrees(v) for v in dq_brake],
                status=status,
                hand_detected=False,
                hand_incline_deg=0.0,
                hand_tilt_deg=0.0,
                hand_roll_deg=0.0,
                hand_pan_deg=0.0,
                dt=dt_act,
                hand_world_pos_m=self.hand_world_pos_m,
            )

        self.last_hand_time = now

        def _sanitize_angle(v: Any) -> float:
            try:
                f = float(v)
                return float(np.clip(f, -180.0, 180.0)) if math.isfinite(f) else 0.0
            except Exception:
                return 0.0

        raw_pan = _sanitize_angle(getattr(hand_result, "pan_deg", 0.0))
        raw_tilt = _sanitize_angle(getattr(hand_result, "tilt_deg", 0.0))
        raw_roll = _sanitize_angle(getattr(hand_result, "roll_deg", 0.0))
        raw_pitch = _sanitize_angle(getattr(hand_result, "pitch_deg", 0.0))

        palm_3d = getattr(hand_result, "palm_3d_m", (0.0, 0.0, 0.45))
        try:
            z_hand_m = float(palm_3d[2]) if (palm_3d is not None and len(palm_3d) >= 3) else 0.45
            if not math.isfinite(z_hand_m) or z_hand_m <= 0.10:
                z_hand_m = 0.45
        except Exception:
            z_hand_m = 0.45

        if R_tool0_cam is None:
            R_tool0_cam = np.eye(3, dtype=np.float64)

        try:
            p_cam_base, R_base_cam, J_actual, J_img = compute_ur3e_image_jacobian(
                q_actual.tolist(),
                R_tool0_cam=R_tool0_cam,
                z_dist_m=z_hand_m,
                pan_rad=math.radians(raw_pan),
                tilt_rad=math.radians(raw_tilt),
            )
            p_hand_cam = np.array([
                z_hand_m * math.tan(math.radians(raw_pan)),
                z_hand_m * math.tan(math.radians(raw_tilt)),
                z_hand_m,
            ], dtype=np.float64)
            p_hand_world = p_cam_base + R_base_cam @ p_hand_cam
            self.hand_world_pos_m = (float(p_hand_world[0]), float(p_hand_world[1]), float(p_hand_world[2]))
        except Exception:
            J_actual = np.zeros((6, 6), dtype=np.float64)
            J_img = np.zeros((2, 6), dtype=np.float64)
            R_base_cam = np.eye(3, dtype=np.float64)
            p_hand_world = np.zeros(3, dtype=np.float64)

        d_pan_ego = d_tilt_ego = d_roll_ego = 0.0
        if self.ego_motion_compensation and self.q_prev_actual is not None:
            dq_act = q_actual - self.q_prev_actual
            d_pt_ego_rad = J_img @ dq_act
            d_pan_ego = math.degrees(float(d_pt_ego_rad[0]))
            d_tilt_ego = math.degrees(float(d_pt_ego_rad[1]))
            d_omega_cam = R_base_cam.T @ (J_actual[3:, :] @ dq_act)
            d_roll_ego = math.degrees(float(d_omega_cam[2]))

        lead_pan_deg = lead_tilt_deg = 0.0
        if self.ego_motion_compensation and actual_joints_rad is not None:
            d_pt_inflight = J_img @ (q_curr - q_actual)
            lead_pan_deg = math.degrees(float(d_pt_inflight[0]))
            lead_tilt_deg = math.degrees(float(d_pt_inflight[1]))

        pan_meas = raw_pan + lead_pan_deg
        tilt_meas = raw_tilt + lead_tilt_deg

        a = self.alpha_smooth
        if self.prev_raw_pan_deg is None:
            self.smooth_pan_deg = pan_meas if self.ego_motion_compensation else a * raw_pan
            self.smooth_tilt_deg = tilt_meas if self.ego_motion_compensation else a * raw_tilt
            self.smooth_pitch_deg = raw_pitch if self.ego_motion_compensation else a * raw_pitch
            self.smooth_roll_deg = raw_roll if self.ego_motion_compensation else a * raw_roll
        else:
            pred_pan = self.smooth_pan_deg + d_pan_ego
            pred_tilt = self.smooth_tilt_deg + d_tilt_ego
            pred_roll = self.smooth_roll_deg + d_roll_ego
            self.smooth_pan_deg = (1.0 - a) * pred_pan + a * pan_meas
            self.smooth_tilt_deg = (1.0 - a) * pred_tilt + a * tilt_meas
            self.smooth_pitch_deg = (1.0 - a) * self.smooth_pitch_deg + a * raw_pitch
            diff_r = math.atan2(
                math.sin(math.radians(raw_roll - pred_roll)),
                math.cos(math.radians(raw_roll - pred_roll)),
            )
            self.smooth_roll_deg = pred_roll + a * math.degrees(diff_r)

        if self.ego_motion_compensation and self.prev_raw_pan_deg is not None:
            d_pan_world = (raw_pan - self.prev_raw_pan_deg) - d_pan_ego
            d_tilt_world = (raw_tilt - self.prev_raw_tilt_deg) - d_tilt_ego
            d_roll_world = (raw_roll - self.prev_raw_roll_deg) - d_roll_ego
            world_ang_change = math.hypot(d_pan_world, d_tilt_world) + 0.5 * abs(d_roll_world)
            if world_ang_change <= 1.25:
                self.stillness_time_s += dt_act
            else:
                self.stillness_time_s = max(0.0, self.stillness_time_s - 2.0 * dt_act)
            self.hand_is_stationary = self.stillness_time_s >= 0.15
        else:
            self.hand_is_stationary = False

        self.q_prev_actual = q_actual.copy()
        self.prev_raw_pan_deg = raw_pan
        self.prev_raw_tilt_deg = raw_tilt
        self.prev_raw_roll_deg = raw_roll
        self.prev_hand_world_pos = p_hand_world.copy()

        if self.ego_motion_compensation:
            alpha_ref = 0.18 if self.hand_is_stationary else 0.10
            self.roll_ref_deg += alpha_ref * (self.smooth_roll_deg - self.roll_ref_deg)
            active_roll_deg = self.smooth_roll_deg - self.roll_ref_deg
        else:
            active_roll_deg = self.smooth_roll_deg

        if self.auto_center_camera:
            center_tol_deg = min(0.90, 0.25 * self.deadband_deg)
            if self.is_centered_lock:
                if (
                    abs(self.smooth_pan_deg) > self.deadband_deg
                    or abs(self.smooth_tilt_deg) > self.deadband_deg
                    or abs(active_roll_deg) > self.deadband_deg * 1.10
                ):
                    self.is_centered_lock = False
            elif (
                abs(self.smooth_pan_deg) <= center_tol_deg
                and abs(self.smooth_tilt_deg) <= center_tol_deg
                and abs(active_roll_deg) <= self.deadband_deg * 0.55
            ):
                self.is_centered_lock = True

            if self.is_centered_lock:
                eff_pan = eff_tilt = eff_roll = 0.0
                raw_inc = self.smooth_tilt_deg + 0.50 * active_roll_deg
                eff_inc = 0.0
            else:
                eff_pan = self.soft_deadband(self.smooth_pan_deg, center_tol_deg * 0.45)
                eff_tilt = self.soft_deadband(self.smooth_tilt_deg, center_tol_deg * 0.45)
                eff_roll = self.soft_deadband(active_roll_deg, self.deadband_deg * 1.10)
                raw_inc = self.smooth_tilt_deg + 0.50 * active_roll_deg
                eff_inc = eff_tilt + 0.50 * eff_roll
        else:
            eff_pan = self.soft_deadband(self.smooth_pan_deg, self.deadband_deg)
            eff_tilt = self.soft_deadband(self.smooth_tilt_deg, self.deadband_deg)
            eff_roll = self.soft_deadband(active_roll_deg, self.deadband_deg * 1.10)
            raw_inc, eff_inc = self.compute_incline_angle(self.smooth_tilt_deg, active_roll_deg, self.smooth_pitch_deg)

        is_aligned = abs(eff_pan) < 1e-4 and abs(eff_inc) < 1e-4 and abs(eff_roll) < 1e-4
        camera_centered = abs(self.smooth_pan_deg) <= self.deadband_deg and abs(self.smooth_tilt_deg) <= self.deadband_deg

        dq_raw = np.zeros(6, dtype=np.float64)
        if is_aligned:
            if self.auto_center_camera and self.is_centered_lock:
                self.dq_prev = np.zeros(6, dtype=np.float64)
        elif self.auto_center_camera and self.mapping_mode.lower() != "jacobian_dls":
            try:
                sign_pan = -1.0 if self.invert_pan else 1.0
                sign_sh = -1.0 if self.invert_shoulder else 1.0
                sign_elb = -1.0 if self.invert_elbow else 1.0
                sign_roll = -1.0 if self.invert_roll else 1.0
                w_sh, w_elb = self._get_mapping_weights()
                v_img = np.array([
                    -sign_pan * 1.55 * self.gain * math.radians(eff_pan),
                    -1.55 * self.gain * math.radians(eff_inc),
                ], dtype=np.float64)
                M = np.zeros((6, 3), dtype=np.float64)
                M[0, 0] = 1.0
                M[1, 1] = sign_sh * w_sh
                M[2, 1] = sign_elb * w_elb
                M[3, 1] = -0.35 * (w_sh + w_elb)
                M[3, 2] = 1.0
                W_red = np.diag([1.2, 1.8, 0.55])
                J_rw = (J_img @ M) @ W_red
                u_red = W_red @ J_rw.T @ np.linalg.solve(J_rw @ J_rw.T + 0.0144 * np.eye(2), v_img)
                dq_raw = M @ u_red
                dq_raw[4] = 0.0
                dq_raw[5] = sign_roll * math.radians(1.10 * self.gain * eff_roll)
            except Exception:
                dq_raw = np.zeros(6, dtype=np.float64)
        elif self.mapping_mode.lower() == "jacobian_dls":
            try:
                _, R_base_tool0, J = compute_ur3e_fk_and_jacobian(q_curr.tolist())
                R_base_cam_dls = R_base_tool0 @ R_tool0_cam
                sign_pan = -1.0 if self.invert_pan else 1.0
                sign_sh = -1.0 if self.invert_shoulder else 1.0
                sign_roll = -1.0 if self.invert_roll else 1.0
                if self.auto_center_camera:
                    v_img = np.array([
                        -sign_pan * 1.50 * self.gain * math.radians(eff_pan),
                        -sign_sh * 1.50 * self.gain * math.radians(eff_inc),
                    ], dtype=np.float64)
                    W_inv = np.diag([1.2, 1.8, 1.8, 0.6, 0.0, 0.0])
                    J_w = J_img @ W_inv
                    dq_raw = W_inv @ J_w.T @ np.linalg.solve(J_w @ J_w.T + 0.0144 * np.eye(2), v_img)
                    dq_raw[5] = sign_roll * math.radians(1.10 * self.gain * eff_roll)
                else:
                    omega_cam = np.array([
                        -sign_sh * math.radians(1.25 * self.gain * eff_inc),
                        sign_pan * math.radians(1.15 * self.gain * eff_pan),
                        sign_roll * math.radians(1.10 * self.gain * eff_roll),
                    ], dtype=np.float64)
                    v_target = np.zeros(6, dtype=np.float64)
                    v_target[3:] = R_base_cam_dls @ omega_cam
                    W_inv = np.diag([1.2, 1.8, 1.8, 0.6, 0.6, 1.2])
                    J_w = J @ W_inv
                    dq_raw = W_inv @ J_w.T @ np.linalg.solve(J_w @ J_w.T + 0.0025 * np.eye(6), v_target)
                    dq_raw[5] = omega_cam[2]
            except Exception:
                dq_raw = np.zeros(6, dtype=np.float64)
        else:
            sign_pan = -1.0 if self.invert_pan else 1.0
            sign_sh = -1.0 if self.invert_shoulder else 1.0
            sign_elb = -1.0 if self.invert_elbow else 1.0
            sign_roll = -1.0 if self.invert_roll else 1.0
            w_sh, w_elb = self._get_mapping_weights()
            v_inc = 1.25 * self.gain * eff_inc
            dq_raw[0] = math.radians(sign_pan * 1.15 * self.gain * eff_pan)
            dq_raw[1] = sign_sh * w_sh * math.radians(v_inc)
            dq_raw[2] = sign_elb * w_elb * math.radians(v_inc)
            dq_raw[3] = -0.35 * (dq_raw[1] + dq_raw[2])
            dq_raw[4] = 0.0
            dq_raw[5] = math.radians(sign_roll * 1.10 * self.gain * eff_roll)

        v_max_rad = math.radians(min(25.0, max(5.0, self.max_joint_speed_deg_s)))
        dq_clamped = np.clip(dq_raw, -v_max_rad, v_max_rad)

        a_max_rad = math.radians(min(60.0, max(10.0, self.max_joint_accel_deg_s2)))
        max_delta = a_max_rad * dt_act
        dq = np.zeros(6, dtype=np.float64)
        for i in range(6):
            delta = dq_clamped[i] - self.dq_prev[i]
            dq[i] = (self.dq_prev[i] + math.copysign(max_delta, delta)) if abs(delta) > max_delta else dq_clamped[i]

        if is_aligned and float(np.max(np.abs(dq))) < math.radians(0.4):
            dq = np.zeros(6, dtype=np.float64)

        q_next = q_curr + dq * dt_act
        status = "ALIGNED" if (is_aligned and float(np.max(np.abs(dq))) < 1e-4) else "TRACKING_ACTIVE"

        for i in range(6):
            min_r = math.radians(self.joint_limits_deg[i][0])
            max_r = math.radians(self.joint_limits_deg[i][1])
            if q_next[i] <= min_r:
                q_next[i] = min_r
                dq[i] = max(0.0, dq[i])
                status = "SAFETY_LIMIT"
            elif q_next[i] >= max_r:
                q_next[i] = max_r
                dq[i] = min(0.0, dq[i])
                status = "SAFETY_LIMIT"

        self.dq_prev = dq.copy()
        return ServoStepResult(
            target_joints_rad=q_next.tolist(),
            target_joints_deg=[math.degrees(v) for v in q_next],
            joint_velocities_rad_s=dq.tolist(),
            joint_deltas_deg=[math.degrees(v * dt_act) for v in dq],
            joint_speeds_deg_s=[math.degrees(v) for v in dq],
            status=status,
            hand_detected=True,
            hand_incline_deg=raw_inc,
            hand_tilt_deg=self.smooth_tilt_deg,
            hand_roll_deg=self.smooth_roll_deg,
            hand_pan_deg=self.smooth_pan_deg,
            dt=dt_act,
            hand_world_pos_m=self.hand_world_pos_m,
            hand_stationary=self.hand_is_stationary,
            camera_centered=camera_centered,
        )
