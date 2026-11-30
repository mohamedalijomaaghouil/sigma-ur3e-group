#!/usr/bin/env python3
"""
ur3e_gem4_assistant.py — Assistant GEM-4, Analyse des Contours & Pick-and-Move Autonome
=======================================================================================
Regroupe les fonctionnalités de commande intelligente et sécurisée du bras UR3e :
  1. Analyse géométrique des contours ArUco / Formes OpenCV (mâchoires opposées,
     largeur exacte en mm, orientation image et projection exacte vers J6 via
     `R_TOOL0_CAM_CALIB`, pose 3D dans `base_link`).
  2. Solveur IK amorti (DLS) haute précision sur chaîne URDF calibrée :
       - Préservation stricte de la branche cinématique (J3, J5) et pince verticale.
       - Multi-graines azimutales J1 (élimine les minima locaux en hémisphère opposé).
       - J6 figé pendant la résolution (compense exactement l'offset XY 2FG7
         `(-2.41, +2.77) mm` sans dérive).
       - Vérification complète des segments de liens contre les obstacles de la cellule.
  3. Machine à états autonome `UR3eAutonomousPickAndMoveFSM` (Look-Mark-Latch).
  4. Client conversationnel Gemma 4 (Ollama local + parseur déterministe FR/EN).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    from ur3e_velocity.ur3e_kinematics import (
        DEFAULT_SAFE_LIMITS_DEG,
        camera_grasp_angle_to_j6_delta_rad,
        compute_ur3e_camera_jacobian,
        compute_ur3e_fk_base_link,
        wrap_angle_rad as _wrap_angle_rad,
    )
    from ur3e_bringup.ur3e_gripper_2fg7 import TCP_2FG_OFFSET_M
except ImportError:
    _WS_SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", ".."))
    for _pkg in ("ur3e_velocity", "ur3e_bringup"):
        _p = os.path.join(_WS_SRC, _pkg)
        if _p not in sys.path:
            sys.path.insert(0, _p)
    from ur3e_velocity.ur3e_kinematics import (
        DEFAULT_SAFE_LIMITS_DEG,
        camera_grasp_angle_to_j6_delta_rad,
        compute_ur3e_camera_jacobian,
        compute_ur3e_fk_base_link,
        wrap_angle_rad as _wrap_angle_rad,
    )
    from ur3e_bringup.ur3e_gripper_2fg7 import TCP_2FG_OFFSET_M

try:
    from .ur3e_object_servo_controller import (
        ObjectTarget,
        UR3eObjectVisualServoController,
    )
except ImportError:
    from ur3e_object_servo_controller import (
        ObjectTarget,
        UR3eObjectVisualServoController,
    )


# ==============================================================================
# 1. Analyse des Contours & Calcul Géométrique de Saisie
# ==============================================================================
@dataclass
class ContourGraspPlan:
    """Plan géométrique de préhension extrait des contours observés."""
    source: str                                  # "aruco" ou "shape"
    label: str                                   # ex: "ArUco #582" ou "Carre Bleu"
    marker_id: Optional[int]
    center_px: Tuple[int, int]                   # Centre de prise (u, v)
    left_jaw_px: Tuple[int, int]                 # Contact mâchoire gauche sur le contour
    right_jaw_px: Tuple[int, int]                # Contact mâchoire droite sur le contour
    contour_pts: np.ndarray                      # Sommets du contour (N, 2) float32
    grasp_angle_deg: float                       # Orientation image [-90, 90] deg
    grasp_width_mm: float                        # Ouverture physique estimée (mm)
    pos_cam_m: Tuple[float, float, float]        # Position 3D dans camera_color_optical_frame (m)
    pos_base_m: Tuple[float, float, float]       # Position 3D dans base_link (m)
    dict_name: str = ""
    is_latched: bool = False                     # True lorsque la cible a été marquée et verrouillée
    num_samples: int = 1
    std_mm: float = 0.0
    j6_delta_deg: Optional[float] = None         # Rotation exacte J6 dans tool0 via R_TOOL0_CAM_CALIB
    grasp_axis_base: Optional[Tuple[float, float, float]] = None  # Axe mâchoires 3D unitaire dans base_link
    timestamp: float = field(default_factory=time.time)

    def __post_init__(self) -> None:
        if self.j6_delta_deg is None:
            self.j6_delta_deg = math.degrees(camera_grasp_angle_to_j6_delta_rad(self.grasp_angle_deg))


def _compute_tool0_fk_and_jacobian(
    joint_angles_rad: List[float],
    tcp_offset_m: Optional[np.ndarray] = TCP_2FG_OFFSET_M,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Cinématique directe et Jacobienne géométrique 6x6 dans `base_link`
    (calibrée sur `config/my_ur3e_calibration.yaml`, avec offset optionnel `TCP_2FG_OFFSET_M`).
    """
    p_tool0, R_tool0, origins, z_axes = compute_ur3e_fk_base_link(joint_angles_rad)
    if tcp_offset_m is not None:
        p_eff = p_tool0 + R_tool0 @ np.asarray(tcp_offset_m, dtype=np.float64)
    else:
        p_eff = p_tool0

    J = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        J[:3, i] = np.cross(z_axes[i], p_eff - origins[i])
        J[3:, i] = z_axes[i]
    return p_eff, R_tool0, J


def _jaw_pair_from_quad(pts: np.ndarray) -> Tuple[Tuple[int, int], Tuple[int, int], float, float]:
    """
    À partir d'un quadrilatère orienté (4, 2), identifie la paire d'arêtes opposées
    séparées par la largeur minimale afin de placer les mors de la pince.
    Retourne (left_jaw_px, right_jaw_px, angle_deg, pixel_width).
    """
    q = np.asarray(pts, dtype=np.float64).reshape(4, 2)
    m01 = 0.5 * (q[0] + q[1])
    m23 = 0.5 * (q[2] + q[3])
    m12 = 0.5 * (q[1] + q[2])
    m30 = 0.5 * (q[3] + q[0])

    d_01_23 = float(np.linalg.norm(m23 - m01))
    d_12_30 = float(np.linalg.norm(m30 - m12))

    if d_01_23 <= d_12_30:
        p1, p2, px_w = m01, m23, d_01_23
    else:
        p1, p2, px_w = m12, m30, d_12_30

    if p1[0] > p2[0]:
        p1, p2 = p2, p1

    dx = float(p2[0] - p1[0])
    dy = float(p2[1] - p1[1])
    angle_deg = math.degrees(math.atan2(dy, dx))
    if angle_deg > 90.0:
        angle_deg -= 180.0
    elif angle_deg < -90.0:
        angle_deg += 180.0

    return (int(round(p1[0])), int(round(p1[1]))), (int(round(p2[0])), int(round(p2[1]))), angle_deg, px_w


def analyze_target_grasp_contour(
    vision_result: Any,
    current_joints_rad: List[float],
    intrinsics: Optional[Any] = None,
    target_type: str = "auto",
    target_id: Optional[int] = None,
    dict_name: str = "",
) -> Optional[ContourGraspPlan]:
    """
    Observe les contours de la cible (ArUco ou forme géométrique) et calcule les points
    de saisie gauche/droite, la largeur en mm, l'angle image, l'incrément J6 calibré
    via `R_TOOL0_CAM_CALIB` et la pose 3D dans `base_link`.
    """
    if vision_result is None or len(current_joints_rad) != 6:
        return None

    p_cam_base, R_base_cam, _ = compute_ur3e_camera_jacobian(current_joints_rad)

    arucos = getattr(vision_result, "arucos", None) or []
    shapes = getattr(vision_result, "shapes", None) or []

    if target_type in ("auto", "aruco") and len(arucos) > 0:
        chosen = arucos[0]
        if target_id is not None:
            for a in arucos:
                if int(a.marker_id) == int(target_id):
                    chosen = a
                    break

        corners = np.asarray(chosen.corners_px, dtype=np.float32).reshape(-1, 2)
        if corners.shape[0] >= 4:
            left_jaw, right_jaw, angle_deg, _ = _jaw_pair_from_quad(corners[:4])
        else:
            cx, cy = int(chosen.center_px[0]), int(chosen.center_px[1])
            left_jaw, right_jaw, angle_deg = (cx - 20, cy), (cx + 20, cy), 0.0

        tvec_m = np.asarray(chosen.tvec_m, dtype=np.float64).ravel()
        pos_cam = (float(tvec_m[0]), float(tvec_m[1]), float(tvec_m[2]))
        pos_base_vec = p_cam_base + R_base_cam @ np.asarray(pos_cam, dtype=np.float64)
        # Pour un ArUco calibré, utiliser directement la taille métrique exacte sans moyenne biaisée
        width_mm = float(getattr(chosen, "marker_size_m", 0.100)) * 1000.0
        j6_delta_deg = math.degrees(camera_grasp_angle_to_j6_delta_rad(angle_deg))
        ang_r = math.radians(float(angle_deg))
        u_base = R_base_cam @ np.array([math.cos(ang_r), math.sin(ang_r), 0.0], dtype=np.float64)
        u_norm = float(np.linalg.norm(u_base))
        if u_norm > 1e-6:
            u_base = u_base / u_norm

        return ContourGraspPlan(
            source="aruco",
            label=f"ArUco #{int(chosen.marker_id)}",
            marker_id=int(chosen.marker_id),
            center_px=(int(chosen.center_px[0]), int(chosen.center_px[1])),
            left_jaw_px=left_jaw,
            right_jaw_px=right_jaw,
            contour_pts=corners,
            grasp_angle_deg=float(angle_deg),
            grasp_width_mm=float(width_mm),
            pos_cam_m=pos_cam,
            pos_base_m=(float(pos_base_vec[0]), float(pos_base_vec[1]), float(pos_base_vec[2])),
            dict_name=dict_name,
            j6_delta_deg=float(j6_delta_deg),
            grasp_axis_base=(float(u_base[0]), float(u_base[1]), float(u_base[2])),
            timestamp=time.time(),
        )

    if target_type in ("auto", "shape") and len(shapes) > 0:
        s = shapes[0]
        box_pts = getattr(s, "box_points", None)
        if box_pts is not None and np.asarray(box_pts).shape[0] >= 4:
            quad = np.asarray(box_pts, dtype=np.float32).reshape(-1, 2)[:4]
            left_jaw, right_jaw, angle_deg, _ = _jaw_pair_from_quad(quad)
        else:
            cx, cy = int(s.center_px[0]), int(s.center_px[1])
            left_jaw, right_jaw, angle_deg = (cx - 20, cy), (cx + 20, cy), float(getattr(s, "orientation_deg", 0.0))
            quad = np.array([[cx - 20, cy - 20], [cx + 20, cy - 20], [cx + 20, cy + 20], [cx - 20, cy + 20]], dtype=np.float32)

        contour_raw = getattr(s, "contour", None)
        contour_pts = (
            np.asarray(contour_raw, dtype=np.float32).reshape(-1, 2)
            if contour_raw is not None and np.asarray(contour_raw).size >= 6
            else quad
        )
        c3d = np.asarray(s.coord_3d_m, dtype=np.float64).ravel()
        pos_cam = (float(c3d[0]), float(c3d[1]), float(c3d[2]))
        pos_base_vec = p_cam_base + R_base_cam @ np.asarray(pos_cam, dtype=np.float64)
        dims = getattr(s, "dims_mm", (50.0, 50.0))
        width_mm = float(min(dims[0], dims[1])) if len(dims) >= 2 else 50.0
        j6_delta_deg = math.degrees(camera_grasp_angle_to_j6_delta_rad(angle_deg))
        ang_r = math.radians(float(angle_deg))
        u_base = R_base_cam @ np.array([math.cos(ang_r), math.sin(ang_r), 0.0], dtype=np.float64)
        u_norm = float(np.linalg.norm(u_base))
        if u_norm > 1e-6:
            u_base = u_base / u_norm

        return ContourGraspPlan(
            source="shape",
            label=f"{s.shape_type} {s.color_name}",
            marker_id=None,
            center_px=(int(s.center_px[0]), int(s.center_px[1])),
            left_jaw_px=left_jaw,
            right_jaw_px=right_jaw,
            contour_pts=contour_pts,
            grasp_angle_deg=float(angle_deg),
            grasp_width_mm=float(width_mm),
            pos_cam_m=pos_cam,
            pos_base_m=(float(pos_base_vec[0]), float(pos_base_vec[1]), float(pos_base_vec[2])),
            dict_name="",
            j6_delta_deg=float(j6_delta_deg),
            grasp_axis_base=(float(u_base[0]), float(u_base[1]), float(u_base[2])),
            timestamp=time.time(),
        )

    return None


def draw_grasp_contour_overlay(frame_bgr: np.ndarray, plan: Optional[ContourGraspPlan]) -> np.ndarray:
    """Dessine en ASCII pur les contours détectés, les mâchoires de saisie et l'état de marquage (verrouillage)."""
    if frame_bgr is None or plan is None:
        return frame_bgr

    out = frame_bgr
    pts = np.asarray(plan.contour_pts, dtype=np.int32).reshape(-1, 1, 2)
    poly_col = (0, 215, 255) if getattr(plan, "is_latched", False) else (0, 255, 180)
    if pts.shape[0] >= 3:
        cv2.polylines(out, [pts], isClosed=True, color=poly_col, thickness=2, lineType=cv2.LINE_AA)

    lx, ly = plan.left_jaw_px
    rx, ry = plan.right_jaw_px
    cx, cy = plan.center_px

    cv2.line(out, (lx, ly), (rx, ry), (0, 220, 255), 2, cv2.LINE_AA)

    dx = float(rx - lx)
    dy = float(ry - ly)
    norm = max(1.0, math.hypot(dx, dy))
    nx, ny = -dy / norm, dx / norm
    jaw_half = 10
    for px, py in ((lx, ly), (rx, ry)):
        p_a = (int(round(px - nx * jaw_half)), int(round(py - ny * jaw_half)))
        p_b = (int(round(px + nx * jaw_half)), int(round(py + ny * jaw_half)))
        cv2.line(out, p_a, p_b, (255, 60, 220), 3, cv2.LINE_AA)
        cv2.circle(out, (px, py), 5, (0, 0, 255), -1)

    cv2.circle(out, (cx, cy), 5, poly_col, -1)

    bx, by, bz = [v * 1000.0 for v in plan.pos_base_m]
    prefix = "[MARQUE & VERROUILLE]" if getattr(plan, "is_latched", False) else "GRASP"
    j6_d = plan.j6_delta_deg if plan.j6_delta_deg is not None else plan.grasp_angle_deg
    lbl_top = f"{prefix} {plan.label} | W={plan.grasp_width_mm:.0f}mm Img={plan.grasp_angle_deg:+.1f}d J6={j6_d:+.1f}d"
    lbl_bot = f"base_link=({bx:+.0f},{by:+.0f},{bz:+.0f})mm"
    tx = max(8, min(out.shape[1] - 420, cx - 120))
    ty = max(22, ly - 16)
    cv2.putText(out, lbl_top, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.40, poly_col, 1, cv2.LINE_AA)
    cv2.putText(out, lbl_bot, (tx, min(out.shape[0] - 10, ty + 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (255, 220, 120), 1, cv2.LINE_AA)
    return out


# ==============================================================================
# 2. Cinématique Inverse Amortie (IK DLS), Évitement d'Obstacles & Marquage Cible
# ==============================================================================
SAFE_WORKSPACE_R_MIN_M = 0.16
SAFE_WORKSPACE_R_MAX_M = 0.45
SAFE_PICK_Z_DEFAULT_M = 0.08
SAFE_APPROACH_CLEARANCE_M = 0.12

WORKCELL_OBSTACLE_BOXES_BASE_LINK = [
    {
        "name": "Ecran Dell (Bureau droite)",
        "xmin": -0.58, "xmax": -0.16,
        "ymin": 0.24,  "ymax": 0.65,
        "zmin": -0.05, "zmax": 0.55,
    },
    {
        "name": "Automate PLC Orange & IHM Schneider (Platine arriere)",
        "xmin": -0.35, "xmax": 0.35,
        "ymin": -0.48, "ymax": -0.14,
        "zmin": -0.05, "zmax": 0.35,
    },
    {
        "name": "Mini-Convoyeur (Platine cote)",
        "xmin": 0.16,  "xmax": 0.48,
        "ymin": -0.42, "ymax": 0.02,
        "zmin": -0.05, "zmax": 0.22,
    },
]


def check_workcell_obstacles(pos_base_m: Tuple[float, float, float], margin_m: float = 0.02) -> Tuple[bool, str]:
    """Vérifie qu'un point 3D (X, Y, Z) dans `base_link` reste hors des boîtes d'obstacles."""
    x, y, z = float(pos_base_m[0]), float(pos_base_m[1]), float(pos_base_m[2])
    for box in WORKCELL_OBSTACLE_BOXES_BASE_LINK:
        if (
            (box["xmin"] - margin_m) <= x <= (box["xmax"] + margin_m)
            and (box["ymin"] - margin_m) <= y <= (box["ymax"] + margin_m)
            and (box["zmin"] - margin_m) <= z <= (box["zmax"] + margin_m)
        ):
            return False, f"Collision potentielle avec '{box['name']}' à ({x*1000:+.0f},{y*1000:+.0f},{z*1000:+.0f})mm"
    return True, ""


def check_robot_links_obstacles(
    joint_angles_rad: List[float],
    tcp_offset_m: Optional[np.ndarray] = TCP_2FG_OFFSET_M,
    margin_m: float = 0.015,
    min_wrist_z_m: float = 0.02,
) -> Tuple[bool, str]:
    """
    Vérifie l'ensemble de la chaîne des segments du bras UR3e (épaule -> coude ->
    poignets -> tool0 -> tcp_2fg) contre les boîtes d'obstacles et le plan table.
    """
    p_tool0, R_tool0, origins, _ = compute_ur3e_fk_base_link(joint_angles_rad)
    pts = list(origins)  # 0..5 = shoulder..wrist_3, 6 = tool0
    if tcp_offset_m is not None:
        pts.append(p_tool0 + R_tool0 @ np.asarray(tcp_offset_m, dtype=np.float64))

    # Vérifier chaque segment à partir de upper_arm (idx 1 -> end)
    for seg_idx in range(1, len(pts) - 1):
        p_a = pts[seg_idx]
        p_b = pts[seg_idx + 1]
        for s in (0.0, 0.33, 0.67, 1.0):
            p_s = (1.0 - s) * p_a + s * p_b
            if seg_idx >= 2 and float(p_s[2]) < min_wrist_z_m:
                return False, f"Segment {seg_idx} sous le plan table (z={p_s[2]*1000:.1f}mm)"
            ok, msg = check_workcell_obstacles((float(p_s[0]), float(p_s[1]), float(p_s[2])), margin_m=margin_m)
            if not ok:
                return False, msg
    return True, ""


def clamp_to_safe_workspace(
    pos_base_m: Tuple[float, float, float],
    min_z_m: float = 0.03,
    max_z_m: float = 0.38,
) -> Tuple[Tuple[float, float, float], bool, str]:
    """Vérifie et borne une coordonnée cible (X, Y, Z) dans l'enveloppe de sécurité UR3e."""
    x, y, z = float(pos_base_m[0]), float(pos_base_m[1]), float(pos_base_m[2])
    r_xy = math.hypot(x, y)
    warnings = []
    valid = True

    if r_xy < SAFE_WORKSPACE_R_MIN_M:
        valid = False
        warnings.append(f"Trop près de la base (r={r_xy*1000:.0f}mm < {SAFE_WORKSPACE_R_MIN_M*1000:.0f}mm)")
        scale = SAFE_WORKSPACE_R_MIN_M / max(1e-6, r_xy)
        x, y = x * scale, y * scale
    elif r_xy > SAFE_WORKSPACE_R_MAX_M:
        valid = False
        warnings.append(f"Hors de portée sécurisée (r={r_xy*1000:.0f}mm > {SAFE_WORKSPACE_R_MAX_M*1000:.0f}mm)")
        scale = SAFE_WORKSPACE_R_MAX_M / r_xy
        x, y = x * scale, y * scale

    is_clear, obs_msg = check_workcell_obstacles((x, y, z))
    if not is_clear:
        valid = False
        warnings.append(obs_msg)

    if z < min_z_m or z > max_z_m:
        warnings.append(f"Z={z*1000:.0f}mm borné dans [{min_z_m*1000:.0f}, {max_z_m*1000:.0f}]mm")
        z = float(np.clip(z, min_z_m, max_z_m))

    return (x, y, z), valid, "; ".join(warnings)


def latch_target_from_observations(
    observations: List[ContourGraspPlan],
    min_z_m: float = 0.05,
    safe_pick_z_m: Optional[float] = None,
    use_fixed_pick_z: bool = True,
) -> Tuple[Optional[ContourGraspPlan], bool, str]:
    """
    Fonctionnement par MARQUAGE (Look-Mark-Latch) : filtre les faux-positifs en zone
    d'obstacle, calcule la médiane robuste 3D et fige le `ContourGraspPlan`.
    """
    if not observations:
        return None, False, "Aucune observation disponible pour le marquage."

    valid_obs: List[ContourGraspPlan] = []
    reject_reasons: List[str] = []
    for obs in observations:
        _, is_ok, warn = clamp_to_safe_workspace(obs.pos_base_m, min_z_m=min_z_m)
        if is_ok:
            valid_obs.append(obs)
        elif warn:
            reject_reasons.append(warn)

    pool = valid_obs if len(valid_obs) > 0 else observations
    aruco_pool = [p for p in pool if p.source == "aruco"]
    if aruco_pool:
        pool = aruco_pool

    counts: Dict[str, int] = {}
    for p in pool:
        counts[p.label] = counts.get(p.label, 0) + 1
    dominant_label = max(counts, key=counts.get)
    coherent = [p for p in pool if p.label == dominant_label]

    xs = np.array([p.pos_base_m[0] for p in coherent], dtype=np.float64)
    ys = np.array([p.pos_base_m[1] for p in coherent], dtype=np.float64)
    zs = np.array([p.pos_base_m[2] for p in coherent], dtype=np.float64)
    med_x, med_y, med_z = float(np.median(xs)), float(np.median(ys)), float(np.median(zs))
    std_mm = float(np.sqrt(np.var(xs) + np.var(ys) + np.var(zs)) * 1000.0)

    clamped_pos, is_safe, warn_txt = clamp_to_safe_workspace((med_x, med_y, med_z), min_z_m=min_z_m)
    if use_fixed_pick_z and safe_pick_z_m is not None:
        final_z = max(min_z_m, float(safe_pick_z_m))
    else:
        final_z = max(min_z_m, clamped_pos[2])

    last = coherent[-1]
    med_width_mm = float(np.median([p.grasp_width_mm for p in coherent]))
    med_angle_deg = float(np.median([p.grasp_angle_deg for p in coherent]))
    j6_vals = [
        float(p.j6_delta_deg) if p.j6_delta_deg is not None
        else math.degrees(camera_grasp_angle_to_j6_delta_rad(p.grasp_angle_deg))
        for p in coherent
    ]
    med_j6_deg = float(np.median(j6_vals))

    # Moyenne directionnelle mod-180 deg de l'axe des mors dans base_link
    jaw_axes = [p.grasp_axis_base for p in coherent if p.grasp_axis_base is not None]
    med_jaw_axis_base: Optional[Tuple[float, float, float]] = None
    if jaw_axes:
        c2 = float(np.median([math.cos(2.0 * math.atan2(a[1], a[0])) for a in jaw_axes]))
        s2 = float(np.median([math.sin(2.0 * math.atan2(a[1], a[0])) for a in jaw_axes]))
        ang_b = 0.5 * math.atan2(s2, c2)
        med_jaw_axis_base = (math.cos(ang_b), math.sin(ang_b), 0.0)

    latched = ContourGraspPlan(
        source=last.source,
        label=last.label,
        marker_id=last.marker_id,
        center_px=last.center_px,
        left_jaw_px=last.left_jaw_px,
        right_jaw_px=last.right_jaw_px,
        contour_pts=last.contour_pts.copy(),
        grasp_angle_deg=med_angle_deg,
        grasp_width_mm=med_width_mm,
        pos_cam_m=last.pos_cam_m,
        pos_base_m=(clamped_pos[0], clamped_pos[1], final_z),
        dict_name=last.dict_name,
        is_latched=True,
        num_samples=len(coherent),
        std_mm=std_mm,
        j6_delta_deg=med_j6_deg,
        grasp_axis_base=med_jaw_axis_base,
        timestamp=time.time(),
    )
    if not is_safe:
        return latched, False, warn_txt or (reject_reasons[-1] if reject_reasons else "Cible hors zone sûre")
    msg = (
        f"Cible '{latched.label}' marquée et verrouillée ({len(coherent)} vues, σ={std_mm:.1f}mm) "
        f"à base_link=({latched.pos_base_m[0]*1000:+.0f}, {latched.pos_base_m[1]*1000:+.0f}, {latched.pos_base_m[2]*1000:+.0f})mm."
    )
    return latched, True, msg


def _run_dls_ik_seed(
    q_seed: np.ndarray,
    p_tgt: np.ndarray,
    j5_vertical_rad: float,
    planar_sum_target: float,
    safe_bounds_deg: List[Tuple[float, float]],
    max_iters: int,
    tcp_offset_m: Optional[np.ndarray],
    enforce_vertical_down: bool,
) -> Tuple[np.ndarray, float]:
    q = q_seed.copy()
    _, R_init, _ = _compute_tool0_fk_and_jacobian(q.tolist(), tcp_offset_m=tcp_offset_m)
    z_des = np.array([0.0, 0.0, -1.0], dtype=np.float64) if enforce_vertical_down else R_init[:, 2].copy()

    damping = 0.038
    for _ in range(max_iters):
        p_curr, R_curr, J = _compute_tool0_fk_and_jacobian(q.tolist(), tcp_offset_m=tcp_offset_m)
        err_p = p_tgt - p_curr
        err_z = np.cross(R_curr[:, 2], z_des)
        if np.linalg.norm(err_p) < 0.0008 and np.linalg.norm(err_z) < 0.012:
            break

        err_task = np.concatenate([err_p, 0.85 * err_z])
        J_eff = J.copy()
        if enforce_vertical_down:
            # Figer J6 pendant la résolution : élimine toute dérive q[5] et permet à J1..J3
            # de compenser exactement l'offset XY (-2.41, +2.77) mm de la pince 2FG7 !
            J_eff[:, 5] = 0.0
        JT = J_eff.T
        dq = JT @ np.linalg.inv(J_eff @ JT + (damping * damping) * np.eye(6)) @ err_task
        step_norm = float(np.max(np.abs(dq)))
        if step_norm > 0.09:
            dq *= 0.09 / step_norm
        q = q + dq

        for i in (0, 1, 2, 5):
            lo = math.radians(safe_bounds_deg[i][0])
            hi = math.radians(safe_bounds_deg[i][1])
            q[i] = float(np.clip(q[i], lo, hi))

        if enforce_vertical_down:
            q[4] = j5_vertical_rad
            q[3] = planar_sum_target - (q[1] + q[2])

        for i in (3, 4):
            lo = math.radians(safe_bounds_deg[i][0])
            hi = math.radians(safe_bounds_deg[i][1])
            q[i] = float(np.clip(q[i], lo, hi))

    p_final, _, _ = _compute_tool0_fk_and_jacobian(q.tolist(), tcp_offset_m=tcp_offset_m)
    return q, float(np.linalg.norm(p_tgt - p_final))


def _shortest_jaw_delta_rad(R_tool0: np.ndarray, u_base_des: np.ndarray) -> float:
    """Calcule la rotation minimale J6 [-pi/2, +pi/2] alignant +-X_tool0 sur u_base_des."""
    u_local = R_tool0.T @ np.asarray(u_base_des, dtype=np.float64)
    delta = math.atan2(float(u_local[1]), float(u_local[0]))
    while delta > 0.5 * math.pi:
        delta -= math.pi
    while delta < -0.5 * math.pi:
        delta += math.pi
    return float(delta)


def solve_ur3e_ik_dls(
    q_init_rad: List[float],
    target_pos_base_m: Tuple[float, float, float],
    target_yaw_delta_rad: float = 0.0,
    max_iters: int = 110,
    min_z_base_m: float = 0.03,
    tcp_offset_m: Optional[np.ndarray] = TCP_2FG_OFFSET_M,
    enforce_vertical_down: bool = True,
    target_jaw_axis_base: Optional[Tuple[float, float, float]] = None,
) -> Tuple[List[float], float]:
    """
    Résout par Pseudo-Inverse Amortie (DLS) multi-graines dans `base_link` les angles
    articulaires amenant le TCP 2FG7 sur `target_pos_base_m` tout en :
      1. Préservant strictement la branche cinématique (signe de J3 et J5),
      2. Maintenant l'orientation désirée des mors dans `base_link` (compensation
         exacte du couplage azimutal ΔJ1 + offset XY 2FG7),
      3. Utilisant des graines azimutales J1 lorsque la cible se trouve dans un autre
         quadrant/hémisphère que `q_init_rad` (évite tout minimum local à ~107 mm).
    """
    q = np.asarray(q_init_rad, dtype=np.float64).copy()
    p_clamped, _, _ = clamp_to_safe_workspace(target_pos_base_m, min_z_m=min_z_base_m)
    p_tgt = np.asarray(p_clamped, dtype=np.float64)

    # Vecteur cible des mors dans base_link (invariant par rapport aux déplacements de J1)
    u_base_des: Optional[np.ndarray] = None
    if target_jaw_axis_base is not None:
        v = np.asarray(target_jaw_axis_base, dtype=np.float64)
        vn = float(np.linalg.norm(v))
        if vn > 1e-6:
            u_base_des = v / vn
    elif abs(target_yaw_delta_rad) > 1e-6:
        _, R_init0, _ = _compute_tool0_fk_and_jacobian(q.tolist(), tcp_offset_m=None)
        ang_d = _wrap_angle_rad(float(target_yaw_delta_rad))
        u_base_des = R_init0 @ np.array([math.cos(ang_d), math.sin(ang_d), 0.0], dtype=np.float64)

    elbow_negative_branch = q[2] <= math.radians(5.0)
    if elbow_negative_branch:
        j3_bounds_deg = (-150.0, -12.0)
        if q[2] > math.radians(-12.0):
            q[2] = math.radians(-60.0)
        j5_vertical_rad = math.radians(90.0) if q[4] >= 0.0 else math.radians(-90.0)
    else:
        j3_bounds_deg = (12.0, 150.0)
        j5_vertical_rad = math.radians(-90.0) if q[4] <= 0.0 else math.radians(90.0)

    if q[1] > math.radians(-15.0):
        q[1] = math.radians(-105.0) if elbow_negative_branch else math.radians(-75.0)

    planar_sum_target = -1.5 * math.pi if j5_vertical_rad > 0.0 else -0.5 * math.pi

    if enforce_vertical_down:
        q[4] = j5_vertical_rad
        q[3] = planar_sum_target - (q[1] + q[2])

    safe_bounds_deg = [
        DEFAULT_SAFE_LIMITS_DEG[0],
        (-168.0, -15.0),
        j3_bounds_deg,
        (-260.0, 80.0),
        (-175.0, 175.0),
        DEFAULT_SAFE_LIMITS_DEG[5],
    ]

    if abs(target_yaw_delta_rad) > 1e-6 and u_base_des is None:
        lo6 = math.radians(safe_bounds_deg[5][0])
        hi6 = math.radians(safe_bounds_deg[5][1])
        q[5] = float(np.clip(q[5] + _wrap_angle_rad(target_yaw_delta_rad), lo6, hi6))

    best_q, best_err = _run_dls_ik_seed(
        q, p_tgt, j5_vertical_rad, planar_sum_target, safe_bounds_deg,
        max_iters, tcp_offset_m, enforce_vertical_down,
    )

    # Si erreur > 4 mm (ex. cible dans l'hémisphère X opposé), tester des graines azimutales J1
    if best_err > 0.004:
        r_xy = max(0.14, math.hypot(float(p_tgt[0]), float(p_tgt[1])))
        d4 = 0.131205
        phi_tgt = math.atan2(float(p_tgt[1]), float(p_tgt[0]))
        alpha_off = math.asin(min(0.98, d4 / r_xy))
        cand_j1 = []
        for base_a in (
            phi_tgt + math.pi - alpha_off,
            phi_tgt + math.pi + alpha_off,
            phi_tgt - alpha_off,
            phi_tgt + alpha_off,
        ):
            delta = _wrap_angle_rad(base_a - float(q[0]))
            cand_j1.append(float(q[0]) + delta)

        for j1_seed in cand_j1:
            if not (math.radians(safe_bounds_deg[0][0]) <= j1_seed <= math.radians(safe_bounds_deg[0][1])):
                continue
            q_s = q.copy()
            q_s[0] = j1_seed
            q_s[1] = math.radians(-105.0) if elbow_negative_branch else math.radians(-75.0)
            q_s[2] = math.radians(-60.0) if elbow_negative_branch else math.radians(60.0)
            if enforce_vertical_down:
                q_s[4] = j5_vertical_rad
                q_s[3] = planar_sum_target - (q_s[1] + q_s[2])
            q_cand, err_cand = _run_dls_ik_seed(
                q_s, p_tgt, j5_vertical_rad, planar_sum_target, safe_bounds_deg,
                max_iters, tcp_offset_m, enforce_vertical_down,
            )
            if err_cand < best_err:
                best_q, best_err = q_cand, err_cand
            if best_err < 0.0012:
                break

    # Compensation exacte J6 sur la posture finale (compense ΔJ1) + passe DLS de polissage
    # pour annuler tout décalage XY induit par l'offset 2FG7 (-2.41, +2.77) mm.
    if u_base_des is not None:
        _, R_cand, _ = _compute_tool0_fk_and_jacobian(best_q.tolist(), tcp_offset_m=None)
        delta_j6 = _shortest_jaw_delta_rad(R_cand, u_base_des)
        lo6 = math.radians(safe_bounds_deg[5][0])
        hi6 = math.radians(safe_bounds_deg[5][1])
        best_q[5] = float(np.clip(best_q[5] + delta_j6, lo6, hi6))
        best_q, best_err = _run_dls_ik_seed(
            best_q, p_tgt, j5_vertical_rad, planar_sum_target, safe_bounds_deg,
            min(45, max_iters), tcp_offset_m, enforce_vertical_down,
        )

    return [float(x) for x in best_q], float(best_err)


def plan_cartesian_linear_waypoints_safe(
    q_start_rad: List[float],
    target_tcp_pos_base_m: Tuple[float, float, float],
    target_yaw_delta_rad: float = 0.0,
    num_waypoints: int = 5,
    min_z_base_m: float = 0.02,
    tcp_offset_m: Optional[np.ndarray] = TCP_2FG_OFFSET_M,
    target_jaw_axis_base: Optional[Tuple[float, float, float]] = None,
) -> Tuple[List[List[float]], float, bool, str]:
    """
    Génère et valide une trajectoire cartésienne rectiligne interpolée (position + yaw linéaire)
    en vérifiant l'absence de collision sur la cible et sur tous les segments de liens,
    ainsi que l'erreur IK finale de chaque waypoint.
    """
    p_clamped, _, _ = clamp_to_safe_workspace(target_tcp_pos_base_m, min_z_m=min_z_base_m)
    obs_ok, obs_msg = check_workcell_obstacles(p_clamped)
    if not obs_ok:
        return [], float("inf"), False, obs_msg

    p_start, R_start, _ = _compute_tool0_fk_and_jacobian(q_start_rad, tcp_offset_m=tcp_offset_m)
    p_end = np.array([
        float(p_clamped[0]),
        float(p_clamped[1]),
        max(float(min_z_base_m), float(p_clamped[2])),
    ], dtype=np.float64)

    u_end_base: Optional[np.ndarray] = None
    if target_jaw_axis_base is not None:
        v = np.asarray(target_jaw_axis_base, dtype=np.float64)
        vn = float(np.linalg.norm(v))
        if vn > 1e-6:
            u_end_base = v / vn
    elif abs(target_yaw_delta_rad) > 1e-6:
        ang_d = _wrap_angle_rad(float(target_yaw_delta_rad))
        u_end_base = R_start @ np.array([math.cos(ang_d), math.sin(ang_d), 0.0], dtype=np.float64)

    waypoints_q: List[List[float]] = []
    q_curr = list(q_start_rad)
    n = max(1, int(num_waypoints))
    max_err_m = 0.0

    ang_start = math.atan2(float(R_start[1, 0]), float(R_start[0, 0]))
    ang_total = 0.0
    if u_end_base is not None:
        ang_end = math.atan2(float(u_end_base[1]), float(u_end_base[0]))
        ang_total = _wrap_angle_rad(ang_end - ang_start)
        if ang_total > 0.5 * math.pi:
            ang_total -= math.pi
        elif ang_total < -0.5 * math.pi:
            ang_total += math.pi

    for k in range(1, n + 1):
        alpha = float(k) / float(n)
        p_k = (1.0 - alpha) * p_start + alpha * p_end
        jaw_k = None
        if u_end_base is not None:
            ak = ang_start + alpha * ang_total
            jaw_k = (math.cos(ak), math.sin(ak), 0.0)
        q_k, err_k = solve_ur3e_ik_dls(
            q_curr,
            (float(p_k[0]), float(p_k[1]), float(p_k[2])),
            target_yaw_delta_rad=0.0,
            max_iters=60,
            min_z_base_m=min_z_base_m,
            tcp_offset_m=tcp_offset_m,
            target_jaw_axis_base=jaw_k,
        )
        max_err_m = max(max_err_m, err_k)
        links_ok, link_msg = check_robot_links_obstacles(q_k, tcp_offset_m=tcp_offset_m)
        if not links_ok:
            return waypoints_q, max_err_m, False, link_msg
        if err_k > 0.020:
            return waypoints_q, max_err_m, False, f"Erreur IK trop élevée au waypoint {k}/{n}: {err_k*1000:.1f}mm"
        waypoints_q.append(q_k)
        q_curr = q_k

    return waypoints_q, max_err_m, True, ""


def compute_cartesian_linear_waypoints(
    q_start_rad: List[float],
    target_tcp_pos_base_m: Tuple[float, float, float],
    target_yaw_delta_rad: float = 0.0,
    num_waypoints: int = 5,
    min_z_base_m: float = 0.02,
    tcp_offset_m: Optional[np.ndarray] = TCP_2FG_OFFSET_M,
    target_jaw_axis_base: Optional[Tuple[float, float, float]] = None,
) -> List[List[float]]:
    """
    Génère une trajectoire cartésienne rectiligne interpolée (position + yaw linéaire sur J6)
    pour le bout de la pince 2FG7 (`tcp_2fg`).
    """
    p_start, R_start, _ = _compute_tool0_fk_and_jacobian(q_start_rad, tcp_offset_m=tcp_offset_m)
    p_end = np.array([
        float(target_tcp_pos_base_m[0]),
        float(target_tcp_pos_base_m[1]),
        max(float(min_z_base_m), float(target_tcp_pos_base_m[2])),
    ], dtype=np.float64)

    u_end_base: Optional[np.ndarray] = None
    if target_jaw_axis_base is not None:
        v = np.asarray(target_jaw_axis_base, dtype=np.float64)
        vn = float(np.linalg.norm(v))
        if vn > 1e-6:
            u_end_base = v / vn
    elif abs(target_yaw_delta_rad) > 1e-6:
        ang_d = _wrap_angle_rad(float(target_yaw_delta_rad))
        u_end_base = R_start @ np.array([math.cos(ang_d), math.sin(ang_d), 0.0], dtype=np.float64)

    waypoints_q: List[List[float]] = []
    q_curr = list(q_start_rad)
    n = max(1, int(num_waypoints))
    ang_start = math.atan2(float(R_start[1, 0]), float(R_start[0, 0]))
    ang_total = 0.0
    if u_end_base is not None:
        ang_end = math.atan2(float(u_end_base[1]), float(u_end_base[0]))
        ang_total = _wrap_angle_rad(ang_end - ang_start)
        if ang_total > 0.5 * math.pi:
            ang_total -= math.pi
        elif ang_total < -0.5 * math.pi:
            ang_total += math.pi

    for k in range(1, n + 1):
        alpha = float(k) / float(n)
        p_k = (1.0 - alpha) * p_start + alpha * p_end
        jaw_k = None
        if u_end_base is not None:
            ak = ang_start + alpha * ang_total
            jaw_k = (math.cos(ak), math.sin(ak), 0.0)
        q_k, _ = solve_ur3e_ik_dls(
            q_curr,
            (float(p_k[0]), float(p_k[1]), float(p_k[2])),
            target_yaw_delta_rad=0.0,
            max_iters=60,
            min_z_base_m=min_z_base_m,
            tcp_offset_m=tcp_offset_m,
            target_jaw_axis_base=jaw_k,
        )
        waypoints_q.append(q_k)
        q_curr = q_k
    return waypoints_q


@dataclass
class FSMCommand:
    """Ordre émis par UR3eAutonomousPickAndMoveFSM vers l'exécuteur ROS 2."""
    cmd_type: str                                # "none", "velocity", "trajectory", "gripper", "done"
    values: List[float] = field(default_factory=list)
    waypoints: List[List[float]] = field(default_factory=list)
    duration_sec: float = 1.5
    gripper_state: str = ""                      # "OPEN" ou "CLOSE"
    gripper_width_mm: Optional[float] = None
    message: str = ""


class UR3eAutonomousPickAndMoveFSM:
    """
    Machine à états exécutant la séquence :
    Détection -> Marquage & Verrouillage -> Approche -> Descente & Saisie ->
    Levage & Déplacement -> Dépose -> Retour observation.
    """

    STATES = (
        "IDLE",
        "SCAN_AND_OBSERVE",
        "MARKED_LATCHED",
        "VISUAL_SERVO_ALIGN",
        "PRE_GRASP_APPROACH",
        "DESCEND_AND_GRASP",
        "LIFT_AND_MOVE",
        "RELEASE_AND_RETRACT",
        "COMPLETED",
        "ABORTED",
    )

    def __init__(self, min_z_base_m: float = 0.06, safe_pick_z_m: float = 0.10):
        self.state: str = "IDLE"
        self.min_z_base_m: float = float(min_z_base_m)
        self.safe_pick_z_m: float = max(float(min_z_base_m), float(safe_pick_z_m))
        self.use_fixed_pick_z: bool = True
        self.mark_and_latch_mode: bool = True
        self.target_type: str = "auto"
        self.target_id: Optional[int] = None
        self.move_direction: str = "left"
        self.observe_only: bool = False
        self.mark_only: bool = False

        self.servo_ctrl = UR3eObjectVisualServoController(
            mode="IBVS",
            gain=0.70,
            desired_z_m=0.35,
            control_depth=False,
            control_yaw=True,
            max_joint_speed_deg_s=8.0,
            max_joint_accel_deg_s2=18.0,
            deadband_px=8.0,
        )

        self.state_enter_time: float = 0.0
        self.phase_wait_until: float = 0.0
        self.phase_timeout_at: float = 0.0
        self.pending_target_joints: Optional[List[float]] = None
        self.substep: int = 0
        self.observed_plans: List[ContourGraspPlan] = []
        self.locked_grasp_plan: Optional[ContourGraspPlan] = None
        self.observe_joints_rad: Optional[List[float]] = None
        self.gripper_status: str = "OPEN"
        self.status_message: str = "En attente de mission."

    def start_mission(
        self,
        target_type: str = "auto",
        target_id: Optional[int] = None,
        move_direction: str = "left",
        observe_only: bool = False,
        mark_only: bool = False,
        now: Optional[float] = None,
    ):
        t = time.time() if now is None else float(now)
        self.target_type = target_type
        self.target_id = target_id
        self.move_direction = move_direction
        self.observe_only = bool(observe_only)
        self.mark_only = bool(mark_only)

        if (
            not self.mark_only
            and not self.observe_only
            and self.locked_grasp_plan is not None
            and getattr(self.locked_grasp_plan, "is_latched", False)
            and self.state == "MARKED_LATCHED"
        ):
            self.substep = 0
            self.pending_target_joints = None
            self.state = "PRE_GRASP_APPROACH"
            self.state_enter_time = t
            self.phase_wait_until = t
            self.phase_timeout_at = t
            self.status_message = (
                f"Exécution sur cible marquée {self.locked_grasp_plan.label} "
                f"(suivi caméra désactivé par sécurité)..."
            )
            return

        self.observed_plans = []
        self.locked_grasp_plan = None
        self.observe_joints_rad = None
        self.pending_target_joints = None
        self.substep = 0
        self.servo_ctrl.reset_stop()
        self.state = "SCAN_AND_OBSERVE"
        self.state_enter_time = t
        self.phase_wait_until = t
        self.phase_timeout_at = t
        self.status_message = "Marquage : observation statique des contours et de la pose 3D..."

    def execute_latched_target(self, move_direction: Optional[str] = None, now: Optional[float] = None) -> bool:
        if self.locked_grasp_plan is None:
            self.status_message = "Aucune cible marquée. Cliquez d'abord sur 'Marquer & Verrouiller Cible'."
            return False
        t = time.time() if now is None else float(now)
        if move_direction is not None:
            self.move_direction = move_direction
        self.mark_only = False
        self.observe_only = False
        self.substep = 0
        self.pending_target_joints = None
        self.state = "PRE_GRASP_APPROACH"
        self.state_enter_time = t
        self.phase_wait_until = t
        self.phase_timeout_at = t
        self.status_message = f"Saisie de la cible marquée {self.locked_grasp_plan.label}..."
        return True

    def abort(self, reason: str = "Mission arrêtée."):
        self.servo_ctrl.emergency_stop()
        self.pending_target_joints = None
        self.state = "ABORTED"
        self.status_message = reason

    def reset(self):
        self.servo_ctrl.reset()
        self.state = "IDLE"
        self.substep = 0
        self.observed_plans = []
        self.locked_grasp_plan = None
        self.pending_target_joints = None
        self.status_message = "Prêt."

    def _compute_destination_base(self, src: Tuple[float, float, float]) -> Tuple[Tuple[float, float, float], bool, str]:
        x, y, z = src
        offsets = {
            "left": (0.0, 0.14, 0.0),
            "right": (0.0, -0.14, 0.0),
            "forward": (0.09, 0.0, 0.0),
            "back": (-0.09, 0.0, 0.0),
        }
        dx, dy, dz = offsets.get(self.move_direction, (0.0, 0.14, 0.0))
        raw_dest = (x + dx, y + dy, max(self.min_z_base_m, z + dz))
        clamped_dest, _, _ = clamp_to_safe_workspace(raw_dest, min_z_m=self.min_z_base_m)
        obs_ok, obs_msg = check_workcell_obstacles(clamped_dest)
        return clamped_dest, obs_ok, obs_msg

    def _trajectory_settled(self, current_joints_rad: List[float], now: float, tol_rad: float = 0.035) -> bool:
        """Vérifie que le délai nominal est écoulé ET que /joint_states a convergé (ou timeout sécurité)."""
        if now < self.phase_wait_until:
            return False
        if self.pending_target_joints is None or len(current_joints_rad) != 6:
            return True
        max_diff = max(abs(_wrap_angle_rad(current_joints_rad[i] - self.pending_target_joints[i])) for i in range(6))
        if max_diff <= tol_rad:
            return True
        return now >= self.phase_timeout_at

    def step(
        self,
        current_joints_rad: List[float],
        grasp_plan: Optional[ContourGraspPlan],
        object_target: Optional[ObjectTarget],
        now: Optional[float] = None,
    ) -> FSMCommand:
        t = time.time() if now is None else float(now)
        if self.state in ("IDLE", "MARKED_LATCHED", "COMPLETED", "ABORTED"):
            return FSMCommand(cmd_type="none", message=self.status_message)

        if self.observe_joints_rad is None and len(current_joints_rad) == 6:
            self.observe_joints_rad = list(current_joints_rad)

        # 1. SCAN_AND_OBSERVE
        if self.state == "SCAN_AND_OBSERVE":
            if grasp_plan is not None:
                self.observed_plans.append(grasp_plan)

            elapsed = t - self.state_enter_time
            if len(self.observed_plans) >= 3 and elapsed >= 0.55:
                latched_plan, is_safe, msg = latch_target_from_observations(
                    self.observed_plans,
                    min_z_m=self.min_z_base_m,
                    safe_pick_z_m=self.safe_pick_z_m,
                    use_fixed_pick_z=self.use_fixed_pick_z,
                )
                if latched_plan is None or (not is_safe and not self.observe_only and not self.mark_only):
                    self.abort(f"Sécurité Marquage : {msg}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)

                self.locked_grasp_plan = latched_plan
                if self.mark_only:
                    self.state = "MARKED_LATCHED"
                    self.status_message = msg
                    return FSMCommand(cmd_type="none", message=self.status_message)

                if self.observe_only:
                    self.servo_ctrl.reset_stop()
                    self.state = "VISUAL_SERVO_ALIGN"
                    self.state_enter_time = t
                    self.status_message = f"{msg} Alignement optique..."
                    return FSMCommand(cmd_type="none", message=self.status_message)

                if self.mark_and_latch_mode:
                    self.state = "PRE_GRASP_APPROACH"
                    self.state_enter_time = t
                    self.substep = 0
                    self.pending_target_joints = None
                    self.status_message = f"{msg} Approche sur cible verrouillée..."
                    return FSMCommand(cmd_type="none", message=self.status_message)

                self.servo_ctrl.reset_stop()
                self.state = "VISUAL_SERVO_ALIGN"
                self.state_enter_time = t
                self.status_message = f"Contours figés ({latched_plan.label}, W={latched_plan.grasp_width_mm:.0f}mm). Alignement 100 Hz..."
                return FSMCommand(cmd_type="none", message=self.status_message)

            if elapsed > 4.0:
                self.abort("Aucune cible valide détectée dans la zone de saisie devant la caméra.")
                return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
            return FSMCommand(cmd_type="none", message=self.status_message)

        # 2. VISUAL_SERVO_ALIGN
        if self.state == "VISUAL_SERVO_ALIGN":
            filtered_target = object_target
            if (
                self.locked_grasp_plan is not None
                and object_target is not None
                and object_target.source != self.locked_grasp_plan.source
            ):
                filtered_target = None

            res = self.servo_ctrl.compute_step(current_joints_rad, filtered_target, now=t)
            elapsed = t - self.state_enter_time

            if (
                grasp_plan is not None
                and self.locked_grasp_plan is not None
                and grasp_plan.label == self.locked_grasp_plan.label
            ):
                _, ok_ws, _ = clamp_to_safe_workspace(grasp_plan.pos_base_m, min_z_m=self.min_z_base_m)
                if ok_ws:
                    pick_z = self.safe_pick_z_m if self.use_fixed_pick_z else grasp_plan.pos_base_m[2]
                    self.locked_grasp_plan = ContourGraspPlan(
                        source=grasp_plan.source,
                        label=grasp_plan.label,
                        marker_id=grasp_plan.marker_id,
                        center_px=grasp_plan.center_px,
                        left_jaw_px=grasp_plan.left_jaw_px,
                        right_jaw_px=grasp_plan.right_jaw_px,
                        contour_pts=grasp_plan.contour_pts.copy(),
                        grasp_angle_deg=grasp_plan.grasp_angle_deg,
                        grasp_width_mm=grasp_plan.grasp_width_mm,
                        pos_cam_m=grasp_plan.pos_cam_m,
                        pos_base_m=(grasp_plan.pos_base_m[0], grasp_plan.pos_base_m[1], max(self.min_z_base_m, pick_z)),
                        dict_name=grasp_plan.dict_name,
                        is_latched=True,
                        num_samples=self.locked_grasp_plan.num_samples,
                        std_mm=self.locked_grasp_plan.std_mm,
                        j6_delta_deg=grasp_plan.j6_delta_deg,
                        timestamp=t,
                    )

            if res.status == "ALIGNED" or elapsed >= 3.2:
                if self.observe_only:
                    self.state = "COMPLETED"
                    self.status_message = f"Observation & alignement terminés ({self.locked_grasp_plan.label if self.locked_grasp_plan else 'Cible'})."
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)

                self.state = "PRE_GRASP_APPROACH"
                self.state_enter_time = t
                self.substep = 0
                self.pending_target_joints = None
                self.status_message = "Approche pré-saisie au-dessus des contours..."
                return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)

            return FSMCommand(cmd_type="velocity", values=res.joint_velocities_rad_s, message=self.status_message)

        # 3. PRE_GRASP_APPROACH
        if self.state == "PRE_GRASP_APPROACH":
            if self.substep == 0:
                assert self.locked_grasp_plan is not None
                bx, by, bz = self.locked_grasp_plan.pos_base_m
                # Transformation exacte caméra -> tool0 J6 via R_TOOL0_CAM_CALIB
                j6_deg = (
                    self.locked_grasp_plan.j6_delta_deg
                    if self.locked_grasp_plan.j6_delta_deg is not None
                    else math.degrees(camera_grasp_angle_to_j6_delta_rad(self.locked_grasp_plan.grasp_angle_deg))
                )
                yaw_rad = math.radians(j6_deg)
                wps, _, ok_wp, wp_err = plan_cartesian_linear_waypoints_safe(
                    current_joints_rad,
                    (bx, by, max(self.min_z_base_m + 0.10, bz + 0.10)),
                    target_yaw_delta_rad=yaw_rad,
                    num_waypoints=5,
                    min_z_base_m=self.min_z_base_m,
                    target_jaw_axis_base=self.locked_grasp_plan.grasp_axis_base,
                )
                if not ok_wp or not wps:
                    self.abort(f"Sécurité Pre-Grasp : {wp_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                self.substep = 1
                self.pending_target_joints = list(wps[-1])
                self.phase_wait_until = t + 1.6
                self.phase_timeout_at = t + 3.0
                self.status_message = "Approche cartésienne Pre-Grasp (TCP 2FG7 + J6 calibré)..."
                return FSMCommand(
                    cmd_type="trajectory",
                    values=wps[-1],
                    waypoints=wps,
                    duration_sec=1.5,
                    message=self.status_message,
                )

            if self._trajectory_settled(current_joints_rad, t):
                self.state = "DESCEND_AND_GRASP"
                self.state_enter_time = t
                self.substep = 0
                self.pending_target_joints = None
            return FSMCommand(cmd_type="none", message=self.status_message)

        # 4. DESCEND_AND_GRASP
        if self.state == "DESCEND_AND_GRASP":
            assert self.locked_grasp_plan is not None
            bx, by, bz = self.locked_grasp_plan.pos_base_m
            if self.substep == 0:
                wps, _, ok_wp, wp_err = plan_cartesian_linear_waypoints_safe(
                    current_joints_rad,
                    (bx, by, max(self.min_z_base_m, bz + 0.015)),
                    num_waypoints=6,
                    min_z_base_m=self.min_z_base_m,
                )
                if not ok_wp or not wps:
                    self.abort(f"Sécurité Descente : {wp_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                self.substep = 1
                self.pending_target_joints = list(wps[-1])
                self.phase_wait_until = t + 1.6
                self.phase_timeout_at = t + 3.0
                self.status_message = "Descente cartésienne rectiligne du TCP 2FG7..."
                return FSMCommand(
                    cmd_type="trajectory",
                    values=wps[-1],
                    waypoints=wps,
                    duration_sec=1.5,
                    message=self.status_message,
                )

            if self.substep == 1 and self._trajectory_settled(current_joints_rad, t):
                self.substep = 2
                self.pending_target_joints = None
                self.gripper_status = "CLOSE"
                self.phase_wait_until = t + 0.6
                self.status_message = f"Saisie de {self.locked_grasp_plan.label} (fermeture pince 2FG7)..."
                return FSMCommand(
                    cmd_type="gripper",
                    gripper_state="CLOSE",
                    gripper_width_mm=0.0,
                    message=self.status_message,
                )

            if self.substep == 2 and t >= self.phase_wait_until:
                self.state = "LIFT_AND_MOVE"
                self.state_enter_time = t
                self.substep = 0
                self.pending_target_joints = None
            return FSMCommand(cmd_type="none", message=self.status_message)

        # 5. LIFT_AND_MOVE
        if self.state == "LIFT_AND_MOVE":
            assert self.locked_grasp_plan is not None
            bx, by, bz = self.locked_grasp_plan.pos_base_m
            if self.substep == 0:
                wps, _, ok_wp, wp_err = plan_cartesian_linear_waypoints_safe(
                    current_joints_rad,
                    (bx, by, max(self.min_z_base_m + 0.12, bz + 0.12)),
                    num_waypoints=5,
                    min_z_base_m=self.min_z_base_m,
                )
                if not ok_wp or not wps:
                    self.abort(f"Sécurité Levage : {wp_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                self.substep = 1
                self.pending_target_joints = list(wps[-1])
                self.phase_wait_until = t + 1.4
                self.phase_timeout_at = t + 2.8
                self.status_message = "Levage cartésien vertical..."
                return FSMCommand(
                    cmd_type="trajectory",
                    values=wps[-1],
                    waypoints=wps,
                    duration_sec=1.3,
                    message=self.status_message,
                )

            if self.substep == 1 and self._trajectory_settled(current_joints_rad, t):
                (dest_x, dest_y, dest_z), dest_ok, dest_err = self._compute_destination_base((bx, by, bz))
                if not dest_ok:
                    self.abort(f"Destination '{self.move_direction}' bloquée par sécurité : {dest_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)

                wps, _, ok_wp, wp_err = plan_cartesian_linear_waypoints_safe(
                    current_joints_rad,
                    (dest_x, dest_y, max(self.min_z_base_m + 0.12, dest_z + 0.12)),
                    num_waypoints=6,
                    min_z_base_m=self.min_z_base_m,
                )
                if not ok_wp or not wps:
                    self.abort(f"Sécurité Déplacement : {wp_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                self.substep = 2
                self.pending_target_joints = list(wps[-1])
                self.phase_wait_until = t + 1.8
                self.phase_timeout_at = t + 3.2
                self.status_message = f"Déplacement cartésien vers destination ({self.move_direction})..."
                return FSMCommand(
                    cmd_type="trajectory",
                    values=wps[-1],
                    waypoints=wps,
                    duration_sec=1.7,
                    message=self.status_message,
                )

            if self.substep == 2 and self._trajectory_settled(current_joints_rad, t):
                self.state = "RELEASE_AND_RETRACT"
                self.state_enter_time = t
                self.substep = 0
                self.pending_target_joints = None
            return FSMCommand(cmd_type="none", message=self.status_message)

        # 6. RELEASE_AND_RETRACT
        if self.state == "RELEASE_AND_RETRACT":
            assert self.locked_grasp_plan is not None
            (dest_x, dest_y, dest_z), dest_ok, dest_err = self._compute_destination_base(self.locked_grasp_plan.pos_base_m)
            if self.substep == 0:
                if not dest_ok:
                    self.abort(f"Sécurité Dépose : {dest_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                wps, _, ok_wp, wp_err = plan_cartesian_linear_waypoints_safe(
                    current_joints_rad,
                    (dest_x, dest_y, max(self.min_z_base_m, dest_z + 0.02)),
                    num_waypoints=5,
                    min_z_base_m=self.min_z_base_m,
                )
                if not ok_wp or not wps:
                    self.abort(f"Sécurité Dépose : {wp_err}")
                    return FSMCommand(cmd_type="velocity", values=[0.0] * 6, message=self.status_message)
                self.substep = 1
                self.pending_target_joints = list(wps[-1])
                self.phase_wait_until = t + 1.5
                self.phase_timeout_at = t + 3.0
                self.status_message = "Descente cartésienne pour dépose..."
                return FSMCommand(
                    cmd_type="trajectory",
                    values=wps[-1],
                    waypoints=wps,
                    duration_sec=1.4,
                    message=self.status_message,
                )

            if self.substep == 1 and self._trajectory_settled(current_joints_rad, t):
                self.substep = 2
                self.pending_target_joints = None
                self.gripper_status = "OPEN"
                self.phase_wait_until = t + 0.5
                self.status_message = "Ouverture pince 2FG7 (objet déposé)..."
                return FSMCommand(
                    cmd_type="gripper",
                    gripper_state="OPEN",
                    gripper_width_mm=None,
                    message=self.status_message,
                )

            if self.substep == 2 and t >= self.phase_wait_until:
                self.substep = 3
                q_home = self.observe_joints_rad if self.observe_joints_rad is not None else current_joints_rad
                self.pending_target_joints = list(q_home)
                self.phase_wait_until = t + 1.6
                self.phase_timeout_at = t + 3.2
                self.status_message = "Retour vers posture d'observation..."
                return FSMCommand(cmd_type="trajectory", values=q_home, duration_sec=1.5, message=self.status_message)

            if self.substep == 3 and self._trajectory_settled(current_joints_rad, t):
                self.state = "COMPLETED"
                self.pending_target_joints = None
                self.status_message = f"Mission réussie : {self.locked_grasp_plan.label} saisi et déplacé ({self.move_direction})."
                return FSMCommand(cmd_type="done", message=self.status_message)

            return FSMCommand(cmd_type="none", message=self.status_message)

        return FSMCommand(cmd_type="none", message=self.status_message)


# ==============================================================================
# 3. Interface Gemma 4 (Ollama Local + Parseur Déterministe Ancré sur la Scène)
# ==============================================================================
@dataclass
class Gem4CommandIntent:
    """Intention structurée extraite d'une requête opérateur pour Gemma 4."""
    action: str                     # "pick_and_move", "observe_contours", "visual_servo", "stop", "status"
    target_type: str = "auto"       # "aruco", "shape", "auto"
    target_id: Optional[int] = None
    move_direction: str = "left"    # "left", "right", "forward", "back"
    reply_fr: str = ""
    backend_used: str = "hybrid_local"


class Gemma4AgentClient:
    """
    Interface conversationnelle Gemma 4 pour la cellule UR3e.
    Combine un parseur sémantique déterministe (réactif < 1 ms) et l'API locale Ollama.
    """

    def __init__(self, ollama_url: str = "http://127.0.0.1:11434", default_model: str = "gemma4:e4b"):
        self.ollama_url = ollama_url.rstrip("/")
        self.selected_model = default_model

    def list_local_models(self, timeout_s: float = 0.8) -> List[str]:
        try:
            req = urllib.request.Request(f"{self.ollama_url}/api/tags", method="GET")
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                return [m.get("name", "") for m in data.get("models", []) if m.get("name")]
        except Exception:
            return []

    def parse_intent(self, prompt: str) -> Gem4CommandIntent:
        txt = prompt.lower().strip()
        target_id = None
        m_id = re.search(r"(?:#|id\s*|marqueur\s*|marker\s*|aruco\s*)(\d+)", txt)
        if m_id:
            target_id = int(m_id.group(1))

        if any(k in txt for k in ("aruco", "mire", "marker", "qr", "tag")):
            target_type = "aruco"
        elif any(k in txt for k in ("forme", "cercle", "carr", "triangle", "rectangle", "hexagone", "shape", "circle", "square")):
            target_type = "shape"
        else:
            target_type = "auto"

        if any(k in txt for k in ("droite", "right")):
            direction = "right"
        elif any(k in txt for k in ("avant", "devant", "forward", "front")):
            direction = "forward"
        elif any(k in txt for k in ("arrière", "arriere", "recule", "back")):
            direction = "back"
        else:
            direction = "left"

        if any(k in txt for k in ("stop", "arrêt", "arret", "annule", "urgence", "halt")):
            action = "stop"
        elif any(k in txt for k in ("saisis", "saisir", "prend", "attrap", "déplace", "deplace", "bouge", "pick", "grasp", "move")):
            action = "pick_and_move"
        elif any(k in txt for k in ("marque ", "marquer", "marquage", "verrouil", "latch", "fige", "lock")) and not any(
            k in txt for k in ("saisis", "saisir", "prend", "déplace", "deplace")
        ):
            action = "mark_and_latch"
        elif any(k in txt for k in ("centre", "align", "suiv", "asserv", "ibvs", "pbvs", "servo")):
            action = "visual_servo"
        elif any(k in txt for k in ("contour", "observ", "regard", "détect", "detect", "analys", "scan", "vois", "quoi")):
            action = "observe_contours"
        else:
            action = "status"

        return Gem4CommandIntent(
            action=action,
            target_type=target_type,
            target_id=target_id,
            move_direction=direction,
        )

    def _build_scene_summary(self, vision_result: Any, grasp_plan: Optional[ContourGraspPlan]) -> str:
        arucos = getattr(vision_result, "arucos", None) or []
        shapes = getattr(vision_result, "shapes", None) or []
        parts = [f"Arucos détectés: {len(arucos)}", f"Formes détectées: {len(shapes)}"]
        if grasp_plan is not None:
            bx, by, bz = [v * 1000.0 for v in grasp_plan.pos_base_m]
            j6_d = grasp_plan.j6_delta_deg if grasp_plan.j6_delta_deg is not None else grasp_plan.grasp_angle_deg
            parts.append(
                f"Plan de prise actif={grasp_plan.label} "
                f"(largeur={grasp_plan.grasp_width_mm:.1f}mm, angle_img={grasp_plan.grasp_angle_deg:+.1f}deg, "
                f"J6={j6_d:+.1f}deg, Base=[{bx:+.1f}, {by:+.1f}, {bz:+.1f}]mm)"
            )
        return " | ".join(parts)

    def query(
        self,
        prompt: str,
        vision_result: Any = None,
        grasp_plan: Optional[ContourGraspPlan] = None,
        use_ollama: bool = True,
    ) -> Gem4CommandIntent:
        intent = self.parse_intent(prompt)
        scene_txt = self._build_scene_summary(vision_result, grasp_plan)

        if intent.action == "stop":
            intent.reply_fr = "Arrêt immédiat demandé : mission et asservissement stoppés par sécurité."
        elif intent.action == "mark_and_latch":
            if grasp_plan is not None:
                bx, by, bz = [v * 1000.0 for v in grasp_plan.pos_base_m]
                j6_d = grasp_plan.j6_delta_deg if grasp_plan.j6_delta_deg is not None else grasp_plan.grasp_angle_deg
                intent.reply_fr = (
                    f"Marquage & verrouillage de {grasp_plan.label} en cours : "
                    f"largeur={grasp_plan.grasp_width_mm:.1f} mm, angle={grasp_plan.grasp_angle_deg:+.1f} deg "
                    f"(J6={j6_d:+.1f} deg), pose base_link=({bx:+.0f}, {by:+.0f}, {bz:+.0f}) mm. Le robot reste immobile."
                )
            else:
                intent.reply_fr = "Marquage demandé : j'analyse les contours fixes devant la caméra pour verrouiller la cible."
        elif intent.action == "pick_and_move":
            if grasp_plan is not None:
                bx, by, bz = [v * 1000.0 for v in grasp_plan.pos_base_m]
                intent.reply_fr = (
                    f"Cible {grasp_plan.label} marquée ({grasp_plan.dict_name or grasp_plan.source}). "
                    f"Contours : largeur {grasp_plan.grasp_width_mm:.0f} mm, orientation {grasp_plan.grasp_angle_deg:+.1f} deg, "
                    f"pose base_link ({bx:+.0f}, {by:+.0f}, {bz:+.0f}) mm. "
                    f"Lancement par marquage (cible verrouillée, sans suivi continu) -> saisie -> déplacement ({intent.move_direction})."
                )
            else:
                intent.reply_fr = (
                    f"Mission 'marquer, saisir et déplacer ({intent.move_direction})' lancée : "
                    "j'attends qu'une cible valide apparaisse dans la zone de saisie."
                )
        elif intent.action == "visual_servo":
            if grasp_plan is not None:
                intent.reply_fr = (
                    f"Alignement visuel 100 Hz activé sur {grasp_plan.label} "
                    f"(centre pixel={grasp_plan.center_px}, angle={grasp_plan.grasp_angle_deg:+.1f} deg)."
                )
            else:
                intent.reply_fr = "Alignement visuel activé : présentez la cible devant la caméra."
        elif intent.action == "observe_contours":
            if grasp_plan is not None:
                bx, by, bz = [v * 1000.0 for v in grasp_plan.pos_base_m]
                intent.reply_fr = (
                    f"Observation des contours de {grasp_plan.label} : mâchoire G={grasp_plan.left_jaw_px}, "
                    f"mâchoire D={grasp_plan.right_jaw_px}, largeur={grasp_plan.grasp_width_mm:.1f} mm, "
                    f"angle={grasp_plan.grasp_angle_deg:+.1f} deg, position base_link=({bx:+.0f}, {by:+.0f}, {bz:+.0f}) mm."
                )
            else:
                intent.reply_fr = f"Aucune cible détectée pour l'instant devant la caméra ({scene_txt})."
        else:
            intent.reply_fr = f"État cellule : {scene_txt}."

        if use_ollama and self.selected_model and not self.selected_model.startswith("Fallback"):
            installed = self.list_local_models(timeout_s=0.4)
            if self.selected_model in installed:
                try:
                    sys_prompt = (
                        "Tu es Gemma 4, l'assistant robotique embarqué du bras UR3e. "
                        "Réponds en 2 phrases brèves en français basées uniquement sur ces capteurs réels : "
                        f"{scene_txt}. Intention détectée : {intent.action} ({intent.move_direction})."
                    )
                    payload = json.dumps({
                        "model": self.selected_model,
                        "prompt": f"{sys_prompt}\nUtilisateur: {prompt}",
                        "stream": False,
                    }).encode("utf-8")
                    req = urllib.request.Request(
                        f"{self.ollama_url}/api/generate",
                        data=payload,
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with urllib.request.urlopen(req, timeout=3.5) as resp:
                        out = json.loads(resp.read().decode("utf-8"))
                        llm_txt = (out.get("response") or "").strip()
                        if llm_txt:
                            intent.reply_fr = llm_txt
                            intent.backend_used = f"ollama:{self.selected_model}"
                except (urllib.error.URLError, TimeoutError, Exception):
                    pass

        return intent
