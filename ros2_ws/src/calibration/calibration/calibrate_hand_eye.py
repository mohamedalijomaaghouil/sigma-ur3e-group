#!/usr/bin/env python3
"""
calibrate_hand_eye.py — Calibration Eye-in-Hand & Benchmark 5 Solveurs OpenCV (Step 2)
======================================================================================
Résout AX = XB via `cv2.calibrateHandEye` en comparant systématiquement les 5 solveurs
officiels OpenCV :
  - TSAI       (Tsai-Lenz, 1989)
  - PARK       (Park-Martin, 1994)
  - HORAUD     (Horaud-Dornaika, 1995)
  - ANDREFF    (Andreff-Horaud-Espiau, 1999)
  - DANIILIDIS (Daniilidis Dual Quaternions, 1999)

Évalue la cohérence métrique de X = ^{tool0}T_{cam} sur l'ensemble des N poses en
mesurant la dispersion (écart-type en mm et degrés) de ^{base}T_{target}^{(k)} =
^{base}T_{tool0}^{(k)} * X * ^{cam}T_{target}^{(k)}.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, asdict
import json
import math
import os
from typing import Dict, List, Tuple

import cv2
import numpy as np

try:
    from ur3e_velocity.ur3e_kinematics import (
        R_TOOL0_CAM_CALIB,
        T_TOOL0_CAM_CALIB,
        compute_ur3e_fk_base_link,
        rot_matrix_to_rpy,
        rpy_to_rot_matrix,
    )
except ImportError:
    import sys
    _VEL_PKG = os.path.abspath(
        os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "ur3e_velocity")
    )
    if _VEL_PKG not in sys.path:
        sys.path.insert(0, _VEL_PKG)
    from ur3e_velocity.ur3e_kinematics import (
        R_TOOL0_CAM_CALIB,
        T_TOOL0_CAM_CALIB,
        compute_ur3e_fk_base_link,
        rot_matrix_to_rpy,
        rpy_to_rot_matrix,
    )

HAND_EYE_METHODS: Dict[str, int] = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


@dataclass
class HandEyeSolverMetrics:
    method: str
    translation_m: List[float]
    rpy_deg: List[float]
    consistency_trans_std_mm: float
    consistency_rot_std_deg: float
    diff_vs_calib_trans_mm: float
    diff_vs_calib_rot_deg: float


def _rotation_angle_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    R_err = R_a.T @ R_b
    tr = float(np.clip((np.trace(R_err) - 1.0) * 0.5, -1.0, 1.0))
    return math.degrees(math.acos(tr))


def benchmark_hand_eye_solvers(
    R_gripper2base: List[np.ndarray],
    t_gripper2base: List[np.ndarray],
    R_target2cam: List[np.ndarray],
    t_target2cam: List[np.ndarray],
) -> List[HandEyeSolverMetrics]:
    """Exécute et évalue les 5 méthodes `cv2.calibrateHandEye` sur le même jeu de poses."""
    if len(R_gripper2base) < 3:
        raise ValueError("Au moins 3 poses variées sont requises pour calibrer AX=XB.")

    results: List[HandEyeSolverMetrics] = []
    n = len(R_gripper2base)

    for name, flag in HAND_EYE_METHODS.items():
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base, R_target2cam, t_target2cam, method=flag
        )
        t_vec = np.asarray(t_cam2gripper, dtype=np.float64).ravel()

        # Reprojection de la mire fixe dans base_link : T_base_target_k = T_base_g_k * X * T_c_target_k
        base_positions = []
        base_rotations = []
        for k in range(n):
            R_bg = np.asarray(R_gripper2base[k], dtype=np.float64)
            t_bg = np.asarray(t_gripper2base[k], dtype=np.float64).ravel()
            R_ct = np.asarray(R_target2cam[k], dtype=np.float64)
            t_ct = np.asarray(t_target2cam[k], dtype=np.float64).ravel()

            p_bt = t_bg + R_bg @ (t_vec + R_cam2gripper @ t_ct)
            R_bt = R_bg @ R_cam2gripper @ R_ct
            base_positions.append(p_bt)
            base_rotations.append(R_bt)

        pos_arr = np.asarray(base_positions, dtype=np.float64)
        mean_pos = np.mean(pos_arr, axis=0)
        trans_std_mm = float(np.sqrt(np.mean(np.sum((pos_arr - mean_pos) ** 2, axis=1))) * 1000.0)

        R_ref = base_rotations[0]
        rot_errs = [_rotation_angle_deg(R_ref, Rk) for Rk in base_rotations]
        rot_std_deg = float(np.std(rot_errs))

        diff_t_mm = float(np.linalg.norm(t_vec - T_TOOL0_CAM_CALIB) * 1000.0)
        diff_r_deg = _rotation_angle_deg(R_cam2gripper, R_TOOL0_CAM_CALIB)

        results.append(HandEyeSolverMetrics(
            method=name,
            translation_m=[round(float(v), 6) for v in t_vec],
            rpy_deg=[round(float(v), 4) for v in rot_matrix_to_rpy(R_cam2gripper)],
            consistency_trans_std_mm=round(trans_std_mm, 4),
            consistency_rot_std_deg=round(rot_std_deg, 4),
            diff_vs_calib_trans_mm=round(diff_t_mm, 4),
            diff_vs_calib_rot_deg=round(diff_r_deg, 4),
        ))

    return results


def generate_synthetic_hand_eye_dataset(
    num_poses: int = 18,
    pnp_trans_noise_m: float = 0.0008,
    pnp_rot_noise_deg: float = 0.15,
    seed: int = 42,
) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
    """
    Génère un jeu réaliste de poses UR3e devant une mire fixe sur le bureau beige
    avec bruit réaliste de mesure solvePnP pour vérifier les 5 solveurs OpenCV.
    """
    rng = np.random.default_rng(seed)
    p_target_base = np.array([0.12, 0.36, 0.02], dtype=np.float64)
    R_base_target = rpy_to_rot_matrix(math.pi, 0.0, 0.25)

    R_g2b: List[np.ndarray] = []
    t_g2b: List[np.ndarray] = []
    R_t2c: List[np.ndarray] = []
    t_t2c: List[np.ndarray] = []

    q_base = np.array([-1.57, -2.05, -1.05, -1.57, 1.57, 0.0], dtype=np.float64)
    for k in range(num_poses):
        ang = 2.0 * math.pi * k / num_poses
        q_k = q_base + np.array([
            0.22 * math.sin(ang),
            0.14 * math.cos(ang),
            -0.18 * math.sin(2.0 * ang),
            0.22 * math.cos(ang) - 0.14 * math.sin(ang),
            0.24 * math.sin(ang + 0.7),
            0.45 * math.cos(ang + 0.3),
        ])
        p_tool0, R_tool0, _, _ = compute_ur3e_fk_base_link(q_k.tolist())
        p_cam = p_tool0 + R_tool0 @ T_TOOL0_CAM_CALIB
        R_cam = R_tool0 @ R_TOOL0_CAM_CALIB

        t_ct = R_cam.T @ (p_target_base - p_cam) + rng.normal(0.0, pnp_trans_noise_m, 3)
        R_noise = rpy_to_rot_matrix(*np.radians(rng.normal(0.0, pnp_rot_noise_deg, 3)))
        R_ct = (R_cam.T @ R_base_target) @ R_noise

        R_g2b.append(R_tool0)
        t_g2b.append(p_tool0.reshape(3, 1))
        R_t2c.append(R_ct)
        t_t2c.append(t_ct.reshape(3, 1))

    return R_g2b, t_g2b, R_t2c, t_t2c


def load_pose_dataset_json(json_path: str) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
    """Charge un jeu d'enregistrements JSON ({'poses': [{'joints_rad': [...], 'tvec_m': [...], 'rvec': [...]}]})."""
    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    for entry in data.get("poses", []):
        p_tool0, R_tool0, _, _ = compute_ur3e_fk_base_link(entry["joints_rad"])
        R_ct, _ = cv2.Rodrigues(np.asarray(entry["rvec"], dtype=np.float64).reshape(3, 1))
        t_ct = np.asarray(entry["tvec_m"], dtype=np.float64).reshape(3, 1)
        R_g2b.append(R_tool0)
        t_g2b.append(p_tool0.reshape(3, 1))
        R_t2c.append(R_ct)
        t_t2c.append(t_ct)
    return R_g2b, t_g2b, R_t2c, t_t2c


def main():
    parser = argparse.ArgumentParser(description="Benchmark des 5 solveurs Hand-Eye OpenCV (Step 2)")
    parser.add_argument("--dataset-json", type=str, default="", help="Chemin vers un jeu de poses JSON enregistré sur cellule")
    parser.add_argument("--out-json", type=str, default="", help="Fichier JSON de sortie")
    parser.add_argument("--self-test", action="store_true", help="Benchmark sur jeu synthétique réaliste autour de ur3e_d435.calib")
    args = parser.parse_args()

    if args.dataset_json and os.path.isfile(args.dataset_json):
        R_g2b, t_g2b, R_t2c, t_t2c = load_pose_dataset_json(args.dataset_json)
    else:
        R_g2b, t_g2b, R_t2c, t_t2c = generate_synthetic_hand_eye_dataset()

    metrics = benchmark_hand_eye_solvers(R_g2b, t_g2b, R_t2c, t_t2c)
    out = [asdict(m) for m in metrics]
    print(json.dumps(out, indent=2))
    if args.out_json:
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)


if __name__ == "__main__":
    main()
