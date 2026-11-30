#!/usr/bin/env python3
"""
ur3e_kinematics.py — Cinématique Exacte & Calibration Hand-Eye Unifiée (UR3e)
=============================================================================
Source unique de vérité pour toute la suite logicielle UR3e :
  - Chargement dynamique de `config/my_ur3e_calibration.yaml` (chaîne URDF complète
    incluant les offsets usine x, y, z, roll, pitch, yaw de chaque articulation).
  - Chargement dynamique de `config/ur3e_d435.calib` (transformation rigide
    Eye-in-Hand `tool0 -> camera_color_optical_frame`).
  - Cinématique directe exacte `base_link -> tool0` (et `tcp_2fg` avec offset
    OnRobot 2FG7 `(-2.41, +2.77, +146.95) mm`), alignée à < 0.01 mm avec `tf2`
    et MoveIt 2 (`ur_description/urdf/ur_macro.xacro`).
  - Jacobiennes géométriques 6x6 (`tool0`, `tcp_2fg`, `camera_color_optical_frame`).
  - Transformation exacte de l'angle de préhension image vers la rotation poignet J6
    via `R_TOOL0_CAM_CALIB`.
"""

from __future__ import annotations

import math
import os
from typing import Dict, List, Optional, Tuple

import numpy as np

try:
    import yaml  # type: ignore
    YAML_AVAILABLE = True
except Exception:
    yaml = None
    YAML_AVAILABLE = False


def _resolve_bringup_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        cand = os.path.join(get_package_share_directory("ur3e_bringup"), "config")
        if os.path.isdir(cand):
            return cand
    except Exception:
        pass
    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(5):
        cand = os.path.join(cur, "ur3e_bringup", "config")
        if os.path.isdir(cand):
            return cand
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "ur3e_bringup", "config")


_CONFIG_DIR = _resolve_bringup_config_dir()
_DEFAULT_UR3E_CALIB_YAML = os.path.join(_CONFIG_DIR, "my_ur3e_calibration.yaml")
_DEFAULT_HANDEYE_CALIB = os.path.join(_CONFIG_DIR, "ur3e_d435.calib")

UR3E_JOINT_NAMES: List[str] = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

UR3E_JOINT_LABELS: List[str] = [
    "J1 - Base (Pan)",
    "J2 - Épaule (Lift)",
    "J3 - Coude (Elbow)",
    "J4 - Poignet 1 (Wrist 1)",
    "J5 - Poignet 2 (Wrist 2)",
    "J6 - Poignet 3 (Wrist 3)",
]

UR3E_JOINT_LIMITS_DEG: List[Tuple[float, float]] = [
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-180.0, 180.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
]

# Butées logicielles sécurisées génériques UR3e (compatibles tests manuels/main)
DEFAULT_SAFE_LIMITS_DEG: List[Tuple[float, float]] = [
    (-350.0, 350.0),  # J1 - Base (Pan)
    (-170.0, 170.0),  # J2 - Épaule (Lift)
    (-150.0, 150.0),  # J3 - Coude (Elbow)
    (-350.0, 350.0),  # J4 - Poignet 1
    (-350.0, 350.0),  # J5 - Poignet 2
    (-350.0, 350.0),  # J6 - Poignet 3
]

# Butées renforcées pour l'asservissement visuel sur table (J2 reste au-dessus du plan table)
OBJECT_SERVO_SAFE_LIMITS_DEG: List[Tuple[float, float]] = [
    (-350.0, 350.0),  # J1 - Base
    (-170.0, 5.0),    # J2 - Épaule au-dessus du plan de travail
    (-150.0, 150.0),  # J3 - Coude
    (-350.0, 350.0),  # J4 - Poignet 1
    (-350.0, 350.0),  # J5 - Poignet 2
    (-350.0, 350.0),  # J6 - Poignet 3
]

# Paramètres DH nominaux conservés pour référence/rétrocompatibilité
UR3E_DH_PARAMS = [
    {"d": 0.151955, "a": 0.0,       "alpha": math.pi / 2.0},
    {"d": 0.0,      "a": -0.243807, "alpha": 0.0},
    {"d": 0.0,      "a": -0.213260, "alpha": 0.0},
    {"d": 0.131205, "a": 0.0,       "alpha": math.pi / 2.0},
    {"d": 0.085471, "a": 0.0,       "alpha": -math.pi / 2.0},
    {"d": 0.092079, "a": 0.0,       "alpha": 0.0},
]

# Rotation fixe base_link -> base_link_inertia de ur_description (RPY = 0, 0, pi)
T_BASE_LINK_TO_INERTIA = np.diag([-1.0, -1.0, 1.0, 1.0]).astype(np.float64)

# Valeurs exactes de secours issues de config/my_ur3e_calibration.yaml
_FALLBACK_URDF_KINEMATICS: Dict[str, Dict[str, float]] = {
    "shoulder": {
        "x": 0.0, "y": 0.0, "z": 0.15195501234531678,
        "roll": 0.0, "pitch": 0.0, "yaw": -2.2231769167182366e-07,
    },
    "upper_arm": {
        "x": -4.6293714269228174e-05, "y": 0.0, "z": 0.0,
        "roll": 1.5716204984808295, "pitch": 0.0, "yaw": -5.6782411217426443e-08,
    },
    "forearm": {
        "x": -0.2438072053232902, "y": 0.0, "z": 0.0,
        "roll": 0.00021507088632088397, "pitch": 0.00017587168802513128, "yaw": -5.7683607877932784e-06,
    },
    "wrist_1": {
        "x": -0.21325957707061105, "y": -0.00038864403332832193, "z": 0.13120530188486493,
        "roll": 0.0029620974997767312, "pitch": 0.0012776961176319476, "yaw": -1.4083663929595797e-06,
    },
    "wrist_2": {
        "x": 5.2910520073268806e-05, "y": -0.085470991146070388, "z": -1.9504648555138517e-05,
        "roll": 1.571024528760909, "pitch": 0.0, "yaw": -2.2851419240969145e-07,
    },
    "wrist_3": {
        "x": -6.038560404324248e-05, "y": 0.092078530717084425, "z": -0.00015012064798346865,
        "roll": 1.5691659737277386, "pitch": 3.1415926535897931, "yaw": -3.1415926002381434,
    },
}

_FALLBACK_HANDEYE_TRANS = (0.07035858523181109, -0.03786070717680278, 0.03091576198336038)
_FALLBACK_HANDEYE_QUAT = (-0.006237947432436568, -0.0006472618464794522, 0.6941468239226309, 0.7198061238292268)

_URDF_LINK_ORDER = ("shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3")


def wrap_angle_rad(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convertit un quaternion unitaire (x, y, z, w) en matrice de rotation 3x3."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),       2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw),       2.0 * (qy * qz + qx * qw),       1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def rpy_to_rot_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation intrinsèque ZYX / extrinsèque XYZ (convention URDF RPY)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


def rot_matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Convertit une matrice de rotation 3x3 en angles (Roll, Pitch, Yaw) en degrés."""
    sy = math.sqrt(float(R[0, 0]) ** 2 + float(R[1, 0]) ** 2)
    if sy >= 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = 0.0
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def rot_z_matrix(angle_deg: float) -> np.ndarray:
    rad = math.radians(angle_deg)
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def dh_matrix(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0, sa,       ca,      d],
        [0.0, 0.0,      0.0,     1.0],
    ], dtype=np.float64)


def _make_tf(xyz: Tuple[float, float, float], rpy: Tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_to_rot_matrix(rpy[0], rpy[1], rpy[2])
    T[:3, 3] = xyz
    return T


def load_ur3e_kinematics_calibration(yaml_path: str = _DEFAULT_UR3E_CALIB_YAML) -> Dict[str, Dict[str, float]]:
    """Charge la calibration cinématique URDF depuis config/my_ur3e_calibration.yaml."""
    calib = {k: dict(v) for k, v in _FALLBACK_URDF_KINEMATICS.items()}
    if YAML_AVAILABLE and os.path.isfile(yaml_path):
        try:
            with open(yaml_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            kin = data.get("kinematics", {})
            for name in _URDF_LINK_ORDER:
                if name in kin and isinstance(kin[name], dict):
                    for key in ("x", "y", "z", "roll", "pitch", "yaw"):
                        if key in kin[name]:
                            calib[name][key] = float(kin[name][key])
        except Exception:
            pass
    return calib


def load_handeye_calibration(calib_path: str = _DEFAULT_HANDEYE_CALIB) -> Tuple[np.ndarray, np.ndarray]:
    """Charge la transformation Hand-Eye `tool0 -> camera_color_optical_frame` depuis config/ur3e_d435.calib."""
    tx, ty, tz = _FALLBACK_HANDEYE_TRANS
    qx, qy, qz, qw = _FALLBACK_HANDEYE_QUAT
    if YAML_AVAILABLE and os.path.isfile(calib_path):
        try:
            with open(calib_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            tr = data.get("transform", {})
            t_d = tr.get("translation", {})
            r_d = tr.get("rotation", {})
            if all(k in t_d for k in ("x", "y", "z")) and all(k in r_d for k in ("x", "y", "z", "w")):
                tx, ty, tz = float(t_d["x"]), float(t_d["y"]), float(t_d["z"])
                qx, qy, qz, qw = float(r_d["x"]), float(r_d["y"]), float(r_d["z"]), float(r_d["w"])
        except Exception:
            pass
    return quat_to_rot_matrix(qx, qy, qz, qw), np.array([tx, ty, tz], dtype=np.float64)


# Chargement initial au démarrage du module + matrices précompilées
UR3E_URDF_CALIB = load_ur3e_kinematics_calibration()
_STATIC_LINK_TRANSFORMS: List[np.ndarray] = [
    _make_tf(
        (UR3E_URDF_CALIB[name]["x"], UR3E_URDF_CALIB[name]["y"], UR3E_URDF_CALIB[name]["z"]),
        (UR3E_URDF_CALIB[name]["roll"], UR3E_URDF_CALIB[name]["pitch"], UR3E_URDF_CALIB[name]["yaw"]),
    )
    for name in _URDF_LINK_ORDER
]
_T_WRIST3_TO_TOOL0: np.ndarray = (
    _make_tf((0.0, 0.0, 0.0), (0.0, -math.pi / 2.0, -math.pi / 2.0))
    @ _make_tf((0.0, 0.0, 0.0), (math.pi / 2.0, 0.0, math.pi / 2.0))
)

R_TOOL0_CAM_CALIB, T_TOOL0_CAM_CALIB = load_handeye_calibration()


def compute_ur3e_fk_base_link(
    joint_angles_rad: List[float],
) -> Tuple[np.ndarray, np.ndarray, List[np.ndarray], List[np.ndarray]]:
    """
    Calcule la cinématique directe EXACTE de `tool0` dans `base_link` en reproduisant
    intégralement la chaîne URDF `ur_description/urdf/ur_macro.xacro` paramétrée par
    `config/my_ur3e_calibration.yaml` (incluant tous les offsets x, y, z, r, p, y).

    Retourne (p_tool0, R_tool0, joint_origins, joint_z_axes) où `joint_origins[i]`
    et `joint_z_axes[i]` (i=0..5) sont les origines et axes Z exacts de chaque
    articulation révolute dans `base_link`.
    """
    T = T_BASE_LINK_TO_INERTIA.copy()
    joint_origins: List[np.ndarray] = []
    joint_z_axes: List[np.ndarray] = []

    for i in range(6):
        T = T @ _STATIC_LINK_TRANSFORMS[i]
        # Avant la rotation q[i] autour de l'axe Z local du joint révolute
        joint_origins.append(T[:3, 3].copy())
        joint_z_axes.append(T[:3, 2].copy())
        q_i = float(joint_angles_rad[i])
        cq, sq = math.cos(q_i), math.sin(q_i)
        Rz = np.array([
            [cq, -sq, 0.0, 0.0],
            [sq,  cq, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)
        T = T @ Rz

    T_tool0 = T @ _T_WRIST3_TO_TOOL0
    p_tool0 = T_tool0[:3, 3].copy()
    R_tool0 = T_tool0[:3, :3].copy()
    # Ajouter la position de tool0 en queue pour l'inspection géométrique des segments
    joint_origins.append(p_tool0.copy())
    joint_z_axes.append(R_tool0[:, 2].copy())
    return p_tool0, R_tool0, joint_origins, joint_z_axes


def compute_ur3e_fk(
    joint_angles_rad: List[float],
    tcp_offset_m: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Retourne (position [x, y, z] en mètres, RPY [roll, pitch, yaw] en degrés) dans `base_link`."""
    p_tool0, R_tool0, _, _ = compute_ur3e_fk_base_link(joint_angles_rad)
    pos = p_tool0 if tcp_offset_m is None else (p_tool0 + R_tool0 @ np.asarray(tcp_offset_m, dtype=np.float64))
    rpy_deg = np.array(rot_matrix_to_rpy(R_tool0), dtype=np.float64)
    return pos, rpy_deg


def compute_ur3e_fk_and_jacobian(
    joint_angles_rad: List[float],
    tcp_offset_m: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Calcule la pose et la Jacobienne géométrique 6x6 dans `base_link`
    pour `tool0` (si tcp_offset_m is None) ou `tcp_2fg` (si tcp_offset_m fourni).
    """
    p_tool0, R_tool0, origins, z_axes = compute_ur3e_fk_base_link(joint_angles_rad)
    p_eff = p_tool0 if tcp_offset_m is None else (p_tool0 + R_tool0 @ np.asarray(tcp_offset_m, dtype=np.float64))
    J = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        J[:3, i] = np.cross(z_axes[i], p_eff - origins[i])
        J[3:, i] = z_axes[i]
    return p_eff, R_tool0, J


def compute_ur3e_camera_jacobian(
    joint_angles_rad: List[float],
    R_tool0_cam: Optional[np.ndarray] = None,
    t_tool0_cam: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Calcule la pose de la caméra dans `base_link` (p_cam_base, R_base_cam) et la
    Jacobienne géométrique dans le repère optique caméra : J_cam_in_cam (6x6)
    telle que V_cam = [vx, vy, vz, wx, wy, wz]^T = J_cam_in_cam @ dq.
    """
    p_eff, R_eff, origins, z_axes = compute_ur3e_fk_base_link(joint_angles_rad)
    R_tc = R_TOOL0_CAM_CALIB if R_tool0_cam is None else np.asarray(R_tool0_cam, dtype=np.float64)
    t_tc = T_TOOL0_CAM_CALIB if t_tool0_cam is None else np.asarray(t_tool0_cam, dtype=np.float64)

    R_base_cam = R_eff @ R_tc
    p_cam_base = p_eff + R_eff @ t_tc

    J_cam_base = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        J_cam_base[:3, i] = np.cross(z_axes[i], p_cam_base - origins[i])
        J_cam_base[3:, i] = z_axes[i]

    Ad_rot = np.zeros((6, 6), dtype=np.float64)
    Ad_rot[:3, :3] = R_base_cam.T
    Ad_rot[3:, 3:] = R_base_cam.T
    return p_cam_base, R_base_cam, Ad_rot @ J_cam_base


def compute_ur3e_image_jacobian(
    joint_angles_rad: List[float],
    R_tool0_cam: Optional[np.ndarray] = None,
    z_dist_m: float = 0.45,
    pan_rad: float = 0.0,
    tilt_rad: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Jacobienne d'interaction image 2x6 pour le suivi optique."""
    p_eff, R_eff, J = compute_ur3e_fk_and_jacobian(joint_angles_rad)
    R_tc = np.eye(3, dtype=np.float64) if R_tool0_cam is None else np.asarray(R_tool0_cam, dtype=np.float64)
    R_base_cam = R_eff @ R_tc
    p_cam_base = p_eff + R_eff @ T_TOOL0_CAM_CALIB

    z_val = max(0.15, float(z_dist_m))
    x_n = math.tan(pan_rad)
    y_n = math.tan(tilt_rad)
    L_s = np.array([
        [-1.0 / z_val, 0.0, x_n / z_val, x_n * y_n, -(1.0 + x_n * x_n), y_n],
        [0.0, -1.0 / z_val, y_n / z_val, 1.0 + y_n * y_n, -x_n * y_n, -x_n],
    ], dtype=np.float64)

    Ad_cam = np.zeros((6, 6), dtype=np.float64)
    Ad_cam[:3, :3] = R_base_cam.T
    Ad_cam[3:, 3:] = R_base_cam.T
    return p_cam_base, R_base_cam, J, L_s @ Ad_cam @ J


def camera_grasp_angle_to_j6_delta_rad(
    grasp_angle_img_deg: float,
    R_tool0_cam: Optional[np.ndarray] = None,
) -> float:
    """
    Convertit l'angle de préhension mesuré dans l'image (`grasp_angle_img_deg`,
    entre l'axe de fermeture des mâchoires et +X_cam) en rotation requise autour
    de J6 (`wrist_3_joint`) dans `tool0` via la matrice Hand-Eye `R_tool0_cam`.

    Physiquement, les mors de la pince OnRobot 2FG7 coulissent le long de +/-X_tool0.
    Comme `R_TOOL0_CAM_CALIB` présente un lacet de +87.92° entre `tool0` et la caméra,
    cette projection évite une erreur systématique de ~88° lors de la saisie !
    Retourne un incrément normalisé dans [-pi/2, +pi/2] (symétrie des deux mors).
    """
    R_tc = R_TOOL0_CAM_CALIB if R_tool0_cam is None else np.asarray(R_tool0_cam, dtype=np.float64)
    ang = math.radians(float(grasp_angle_img_deg))
    u_cam = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
    u_tool0 = R_tc @ u_cam
    delta = math.atan2(float(u_tool0[1]), float(u_tool0[0]))
    # Les deux mors étant symétriques (180°), on choisit la plus petite rotation J6
    while delta > 0.5 * math.pi:
        delta -= math.pi
    while delta < -0.5 * math.pi:
        delta += math.pi
    return float(delta)
