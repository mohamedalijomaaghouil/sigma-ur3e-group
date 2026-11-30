#!/usr/bin/env python3
"""
benchmark_step4_servo.py — Benchmark Comparatif IBVS vs PBVS vs Hybride 2.5D (Step 4)
======================================================================================
Exécute une simulation cinématique en boucle fermée à 100 Hz sur la chaîne exacte
UR3e + Eye-in-Hand (`ur3e_kinematics.py` + `ur3e_object_servo_controller.py`)
pour comparer quantitativement les 3 lois exigées par `Project-3A.pdf` (Step 4) :
  1. IBVS (4 coins L_s ∈ R^{8×6})
  2. PBVS (erreur 3D repère caméra + régulation d'attitude)
  3. HYBRID_25D (centrage 2D + log(Z/Z*) + régulation d'assiette)

Exporte les journaux CSV et (si matplotlib disponible) génère les courbes de convergence
dans le répertoire choisi (`reports/step 4/images/` par défaut si `--plot` demandé).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, asdict
import json
import math
import os
from typing import List, Optional, Tuple

import numpy as np

try:
    from ur3e_velocity.ur3e_kinematics import compute_ur3e_camera_jacobian, rpy_to_rot_matrix
except ImportError:
    import sys
    _VEL_PKG = os.path.abspath(
        os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "ur3e_velocity")
    )
    if _VEL_PKG not in sys.path:
        sys.path.insert(0, _VEL_PKG)
    from ur3e_velocity.ur3e_kinematics import compute_ur3e_camera_jacobian, rpy_to_rot_matrix

try:
    from .ur3e_object_servo_controller import (
        ObjectTarget,
        ServoBenchmarkLogger,
        UR3eObjectVisualServoController,
    )
except ImportError:
    from ur3e_object_servo_controller import (
        ObjectTarget,
        ServoBenchmarkLogger,
        UR3eObjectVisualServoController,
    )


@dataclass
class ServoBenchmarkSummary:
    mode: str
    steps: int
    converged: bool
    convergence_time_s: float
    initial_err_px: float
    final_err_px: float
    final_dz_mm: float
    final_yaw_deg: float
    final_tilt_err_deg: float
    camera_path_length_m: float
    straightness_ratio: float


def simulate_servo_mode(
    mode: str,
    q_init_deg: Optional[List[float]] = None,
    target_offset_base_m: Tuple[float, float, float] = (0.045, -0.035, 0.02),
    target_yaw_deg: float = 15.0,
    desired_z_m: float = 0.32,
    max_steps: int = 600,
    dt: float = 0.01,
    csv_out: Optional[str] = None,
) -> Tuple[ServoBenchmarkSummary, ServoBenchmarkLogger]:
    """Simule un asservissement visuel en boucle fermée à 100 Hz sur cible ArUco 100 mm."""
    if q_init_deg is None:
        q_init_deg = [-90.0, -112.0, -68.0, -90.0, 90.0, 0.0]
    q = np.radians(np.asarray(q_init_deg, dtype=np.float64))

    p_cam0, R_cam0, _ = compute_ur3e_camera_jacobian(q.tolist())
    # Cible posée sur la table devant la caméra avec décalage initial et rotation yaw
    p_target_base = np.array([
        float(p_cam0[0]) + target_offset_base_m[0],
        float(p_cam0[1]) + target_offset_base_m[1],
        float(p_cam0[2]) - 0.36,
    ], dtype=np.float64)
    # Repère objet : Z_obj vers le haut (+[0,0,1] = -Z_cam lorsque vertical vers le bas)
    R_base_target = rpy_to_rot_matrix(math.pi, 0.0, math.radians(target_yaw_deg)) @ R_cam0
    # Assurer une cible plane horizontale (Z_target = [0, 0, +1] dans base_link, face vers caméra)
    ca, sa = math.cos(math.radians(target_yaw_deg)), math.sin(math.radians(target_yaw_deg))
    R_base_target = np.array([
        [ca, -sa, 0.0],
        [sa,  ca, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    # Ajuster pour que à yaw=0, +X_obj soit aligné avec +X_cam0 et +Y_obj avec -Y_cam0
    R_base_target = R_cam0 @ np.array([
        [ca, -sa, 0.0],
        [-sa, -ca, 0.0],
        [0.0, 0.0, -1.0],
    ], dtype=np.float64)

    half_s = 0.050  # 100 mm ArUco
    corners_obj = np.array([
        [-half_s,  half_s, 0.0],
        [ half_s,  half_s, 0.0],
        [ half_s, -half_s, 0.0],
        [-half_s, -half_s, 0.0],
    ], dtype=np.float64)
    corners_base = p_target_base.reshape(1, 3) + (R_base_target @ corners_obj.T).T

    fx, fy, cx, cy = 603.84, 603.90, 333.57, 240.0

    ctrl = UR3eObjectVisualServoController(
        mode=mode,
        gain=0.95,
        desired_z_m=desired_z_m,
        control_depth=True,
        control_yaw=True,
        max_joint_speed_deg_s=15.0,
        max_joint_accel_deg_s2=40.0,
        deadband_px=2.0,
        deadband_z_m=0.004,
        deadband_yaw_deg=1.5,
    )
    logger = ServoBenchmarkLogger()

    cam_positions: List[np.ndarray] = []
    t = 0.0
    converged = False
    conv_time = max_steps * dt
    initial_err_px = 0.0

    for step in range(max_steps):
        p_cam, R_base_cam, _ = compute_ur3e_camera_jacobian(q.tolist())
        cam_positions.append(p_cam.copy())

        p_obj_cam = R_base_cam.T @ (p_target_base - p_cam)
        R_cam_obj = R_base_cam.T @ R_base_target

        # Projection perspective des 4 coins
        corners_cam = (R_base_cam.T @ (corners_base - p_cam).T).T
        corners_px = [
            (cx + fx * float(pt[0]) / max(0.05, float(pt[2])), cy + fy * float(pt[1]) / max(0.05, float(pt[2])))
            for pt in corners_cam
        ]
        u_c = cx + fx * float(p_obj_cam[0]) / max(0.05, float(p_obj_cam[2]))
        v_c = cy + fy * float(p_obj_cam[1]) / max(0.05, float(p_obj_cam[2]))
        yaw_meas_deg = math.degrees(math.atan2(float(R_cam_obj[1, 0]), float(R_cam_obj[0, 0])))

        tgt = ObjectTarget(
            source="aruco",
            label="ArUco #582",
            center_px=(u_c, v_c),
            pos_cam_m=(float(p_obj_cam[0]), float(p_obj_cam[1]), float(p_obj_cam[2])),
            orientation_deg=yaw_meas_deg,
            fx=fx, fy=fy, cx=cx, cy=cy,
            corners_px=corners_px,
            rot_cam_target=R_cam_obj,
            marker_size_m=0.100,
            timestamp=t,
        )
        res = ctrl.compute_step(q.tolist(), tgt, now=t)
        logger.record(t, res, p_cam_base=p_cam)
        if step == 0:
            initial_err_px = res.error_norm_px

        if res.status == "ALIGNED":
            converged = True
            conv_time = t
            break

        q = q + np.asarray(res.joint_velocities_rad_s, dtype=np.float64) * dt
        t += dt

    p_cam_end, R_cam_end, _ = compute_ur3e_camera_jacobian(q.tolist())
    cam_positions.append(p_cam_end.copy())
    diffs = np.diff(np.asarray(cam_positions), axis=0)
    path_len = float(np.sum(np.linalg.norm(diffs, axis=1)))
    chord_len = float(np.linalg.norm(cam_positions[-1] - cam_positions[0]))
    straightness = (path_len / max(1e-6, chord_len)) if chord_len > 1e-4 else 1.0
    tilt_err_deg = math.degrees(math.acos(float(np.clip(-R_cam_end[2, 2], -1.0, 1.0))))

    if csv_out:
        logger.save_csv(csv_out)

    last_row = logger.rows[-1]
    summary = ServoBenchmarkSummary(
        mode=mode,
        steps=len(logger.rows),
        converged=converged,
        convergence_time_s=round(conv_time, 3),
        initial_err_px=round(initial_err_px, 2),
        final_err_px=round(float(last_row[5]), 3),
        final_dz_mm=round(float(last_row[8]) * 1000.0, 2),
        final_yaw_deg=round(float(last_row[9]), 2),
        final_tilt_err_deg=round(tilt_err_deg, 2),
        camera_path_length_m=round(path_len, 4),
        straightness_ratio=round(straightness, 3),
    )
    return summary, logger


def run_all_benchmarks(
    out_dir: Optional[str] = None,
    plot_path: Optional[str] = None,
) -> List[ServoBenchmarkSummary]:
    summaries: List[ServoBenchmarkSummary] = []
    loggers: List[Tuple[str, ServoBenchmarkLogger]] = []
    for mode in ("IBVS", "PBVS", "HYBRID_25D"):
        csv_path = os.path.join(out_dir, f"servo_{mode.lower()}.csv") if out_dir else None
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        summary, logger = simulate_servo_mode(mode=mode, csv_out=csv_path)
        summaries.append(summary)
        loggers.append((mode, logger))

    if plot_path:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        os.makedirs(os.path.dirname(os.path.abspath(plot_path)), exist_ok=True)
        fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.0), dpi=150)
        labels = {"IBVS": "IBVS (4 corners)", "PBVS": "PBVS (3D)", "HYBRID_25D": "Hybrid 2.5D"}
        colors = {"IBVS": "#1f77b4", "PBVS": "#d62728", "HYBRID_25D": "#2ca02c"}
        for mode, logger in loggers:
            t_arr = [r[0] for r in logger.rows]
            err_px = [r[5] for r in logger.rows]
            dz_mm = [abs(r[8]) * 1000.0 for r in logger.rows]
            yaw_deg = [abs(r[9]) for r in logger.rows]
            axes[0].plot(t_arr, err_px, label=labels[mode], color=colors[mode], lw=1.8)
            axes[1].plot(t_arr, dz_mm, label=labels[mode], color=colors[mode], lw=1.8)
            axes[2].plot(t_arr, yaw_deg, label=labels[mode], color=colors[mode], lw=1.8)

        axes[0].set_title("Image Error (px)")
        axes[0].set_xlabel("Time (s)")
        axes[0].set_ylabel("||e|| (px)")
        axes[0].grid(True, alpha=0.35)
        axes[0].legend(fontsize=8)

        axes[1].set_title("Depth Error |Z - Z*| (mm)")
        axes[1].set_xlabel("Time (s)")
        axes[1].set_ylabel("|dZ| (mm)")
        axes[1].grid(True, alpha=0.35)

        axes[2].set_title("Orientation Error |Yaw| (deg)")
        axes[2].set_xlabel("Time (s)")
        axes[2].set_ylabel("|Yaw| (deg)")
        axes[2].grid(True, alpha=0.35)

        fig.tight_layout()
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)

    return summaries


def main():
    parser = argparse.ArgumentParser(description="Benchmark comparatif IBVS vs PBVS vs Hybride 2.5D (Step 4)")
    parser.add_argument("--out-dir", type=str, default="", help="Répertoire de sauvegarde des CSV")
    parser.add_argument("--plot", type=str, default="", help="Chemin PNG de sortie pour les courbes")
    args = parser.parse_args()
    out = args.out_dir if args.out_dir else None
    plot = args.plot if args.plot else None
    summaries = run_all_benchmarks(out_dir=out, plot_path=plot)
    print(json.dumps([asdict(s) for s in summaries], indent=2))


if __name__ == "__main__":
    main()
