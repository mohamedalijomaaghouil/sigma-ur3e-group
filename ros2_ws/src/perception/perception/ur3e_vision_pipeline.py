#!/usr/bin/env python3
"""
ur3e_vision_pipeline.py
=======================
Moteur de Vision par Ordinateur Complet pour Caméra Intel RealSense D435 & UR3e :
  1. Estimation de Coordonnées 2D (pixels u, v) & Métriques 3D (X, Y, Z en mètres/cm)
     dans le repère optique caméra (camera_color_optical_frame).
  2. Reconnaissance de Formes Géométriques 2D (Cercle, Triangle, Carré, Rectangle, Polygones),
     centroïdes, dimensions (mm), orientation/inclinaison principale θ et couleur dominante HSV.
  3. Détection & Pose 6D de Mires ArUco pour la Calibration (solvePnP, axes 3D XYZ,
     distance euclidienne, angles Roll/Pitch/Yaw, support DICT_5X5_1000 #582 et multi-dictionnaires).
  4. Suivi de Main & Inclinaison (MediaPipe Hands 21 landmarks 3D, centre paume,
     axe directeur STOP 0°, angle de roulis, normale 3D de la paume et classification de gestes).
  5. Incrustations Graphiques & HUD Visuel Haute Lisibilité (badges de coordonnées,
     repère optique caméra, réticule, jauges angulaires et mire synthétique de simulation).

Auteurs : AIR Robotics — UR3e Vision Team
"""

import os
import math
import time
import threading
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Any

# Éviter les avertissements de cache Matplotlib et TensorFlow provoqués par les sous-modules MediaPipe
os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib-ur3e-vision")
os.environ.setdefault("TF_ENABLE_ONEDNN_OPTS", "0")
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
os.makedirs("/tmp/matplotlib-ur3e-vision", exist_ok=True)

# Correction dynamique du chemin mpl_toolkits pour la compatibilité Matplotlib 3.10+ & Axes3D
try:
    import site
    import mpl_toolkits
    _local_mpl = os.path.join(site.getusersitepackages(), 'mpl_toolkits')
    if hasattr(mpl_toolkits, '__path__') and os.path.isdir(_local_mpl) and _local_mpl not in mpl_toolkits.__path__:
        mpl_toolkits.__path__.insert(0, _local_mpl)
except Exception:
    pass

import cv2
import numpy as np


# ==============================================================================
# Compatibilité OpenCV ArUco (Ubuntu 24.04 python3-opencv 4.6 vs OpenCV 4.7+)
# ==============================================================================
def create_aruco_detector_parameters():
    """
    Crée une instance initialisée de DetectorParameters compatible à la fois avec :
      - OpenCV 4.6 (paquet apt python3-opencv d'Ubuntu 24.04 LTS / ROS 2 Jazzy,
        où cv2.aruco.DetectorParameters() renvoie un pointeur C++ nul provoquant un SIGSEGV)
      - OpenCV >= 4.7 (où DetectorParameters_create() a été remplacé par DetectorParameters())
    """
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


if hasattr(cv2, "aruco"):
    if not hasattr(cv2.aruco, "generateImageMarker") and hasattr(cv2.aruco, "drawMarker"):
        def _generate_image_marker_compat(dictionary, marker_id: int, side_pixels: int, img=None, border_bits: int = 1):
            if img is not None:
                return cv2.aruco.drawMarker(dictionary, int(marker_id), int(side_pixels), img, int(border_bits))
            return cv2.aruco.drawMarker(dictionary, int(marker_id), int(side_pixels), borderBits=int(border_bits))
        cv2.aruco.generateImageMarker = _generate_image_marker_compat

    if not hasattr(cv2.aruco, "ArucoDetector") and hasattr(cv2.aruco, "detectMarkers"):
        class _ArucoDetectorCompat:
            """Wrapper compatible OpenCV 4.7+ ArucoDetector pour OpenCV 4.6 (Ubuntu 24.04 apt)."""
            def __init__(self, dictionary, detectorParams=None):
                self.dictionary = dictionary
                self.detectorParams = detectorParams if detectorParams is not None else create_aruco_detector_parameters()

            def detectMarkers(self, image):
                return cv2.aruco.detectMarkers(image, self.dictionary, parameters=self.detectorParams)

        cv2.aruco.ArucoDetector = _ArucoDetectorCompat

# Connexions anatomiques des 21 landmarks de la main (MediaPipe)
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),        # Pouce
    (0, 5), (5, 6), (6, 7), (7, 8),        # Index
    (5, 9), (9, 10), (10, 11), (11, 12),   # Majeur
    (9, 13), (13, 14), (14, 15), (15, 16), # Annulaire
    (13, 17), (17, 18), (18, 19), (19, 20),# Auriculaire
    (0, 17)                                # Base paume
]

# MediaPipe Hands (import sécurisé avec fallback automatique)
try:
    import mediapipe as mp
    MEDIAPIPE_AVAILABLE = hasattr(mp, "solutions") and hasattr(mp.solutions, "hands")
except Exception:
    mp = None
    MEDIAPIPE_AVAILABLE = False


# ==============================================================================
# Utility Classes: Translatable Strings & Signal Smoothing
# ==============================================================================
class LabelStr(str):
    """
    Translatable string displaying in English by default while retaining
    seamless equality and set membership compatibility with French labels.
    """
    def __new__(cls, en: str, fr: Optional[str] = None):
        s = super().__new__(cls, str(en))
        s.en = str(en)
        s.fr = str(fr if fr is not None else en)
        return s

    def __eq__(self, other: Any) -> bool:
        if not isinstance(other, str):
            return False
        return super().__eq__(other) or other == self.fr or other == self.en

    def __hash__(self) -> int:
        return hash(self.fr)


class AdaptiveAngleSmoother:
    """
    Adaptive Exponential Moving Average (EMA) filter.
    Smooths high-frequency sensor jitter while tracking rapid intentional motion with zero lag.
    """
    def __init__(self, alpha_slow: float = 0.35, alpha_fast: float = 0.85, vel_thresh: float = 3.5):
        self.alpha_slow = alpha_slow
        self.alpha_fast = alpha_fast
        self.vel_thresh = vel_thresh
        self.val: Optional[float] = None

    def filter(self, raw_val: float) -> float:
        if self.val is None:
            self.val = float(raw_val)
            return float(raw_val)
        diff = abs(raw_val - self.val)
        t = min(1.0, diff / max(1e-4, self.vel_thresh))
        alpha = self.alpha_slow + t * (self.alpha_fast - self.alpha_slow)
        self.val = self.val + alpha * (raw_val - self.val)
        return float(self.val)

    def reset(self):
        self.val = None


class UsbCameraThread(threading.Thread):
    """
    Non-blocking background video acquisition thread for USB / V4L2 cameras (e.g. Intel RealSense D435).
    Features:
    - Ring buffer size 1 (cv2.CAP_PROP_BUFFERSIZE = 1) eliminating multi-frame latency queue (~150 ms reduction).
    - MJPG FourCC codec request enabling steady 30 FPS across USB 2.0 / 3.0 interfaces.
    - Automatic backend fallback (CAP_V4L2 -> default backend) for maximum platform compatibility.
    - Thread-safe latest-frame cache preventing Qt UI thread blocking.
    """
    def __init__(self, dev_indices):
        super().__init__(daemon=True)
        if isinstance(dev_indices, int):
            self.dev_indices = [dev_indices]
        else:
            self.dev_indices = list(dev_indices)
        self.running = True
        self.lock = threading.Lock()
        self.latest_frame: Optional[np.ndarray] = None
        self.opened = False
        self.fps = 0.0
        self._frame_count = 0
        self._last_fps_t = time.time()
        self.active_dev_idx = -1

    def run(self):
        cap = None
        for idx in self.dev_indices:
            try:
                c = cv2.VideoCapture(idx, cv2.CAP_V4L2)
                if not c.isOpened():
                    c = cv2.VideoCapture(idx)
                if c.isOpened():
                    c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    try:
                        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                    except Exception:
                        pass
                    c.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    c.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    c.set(cv2.CAP_PROP_FPS, 30)
                    ret, test_f = c.read()
                    if ret and test_f is not None:
                        cap = c
                        self.active_dev_idx = idx
                        self.opened = True
                        break
                    else:
                        c.release()
            except Exception:
                pass

        if cap is None or not cap.isOpened():
            self.opened = False
            return

        try:
            while self.running:
                ret, frame = cap.read()
                if not ret or frame is None:
                    time.sleep(0.01)
                    continue
                with self.lock:
                    self.latest_frame = frame
                self._frame_count += 1
                now = time.time()
                dt = now - self._last_fps_t
                if dt >= 1.0:
                    self.fps = self._frame_count / dt
                    self._frame_count = 0
                    self._last_fps_t = now
            cap.release()
        except Exception:
            pass

    def get_frame(self) -> Optional[np.ndarray]:
        with self.lock:
            if self.latest_frame is not None:
                return self.latest_frame.copy()
            return None

    def stop(self):
        self.running = False


# ==============================================================================
# Modèle d'Intrinsèques Caméra & Estimation Métrique 3D
# ==============================================================================
@dataclass
class CameraIntrinsics:
    """
    Paramètres intrinsèques de la caméra (modèle sténopé pinhole).
    Par défaut calibrés pour le capteur couleur Intel RealSense D435 (640x480).
    S'adapte automatiquement à toute autre résolution par homothétie.
    """
    fx: float = 615.0
    fy: float = 615.0
    cx: float = 320.0
    cy: float = 240.0
    width: int = 640
    height: int = 480
    dist_coeffs: np.ndarray = field(default_factory=lambda: np.zeros(5, dtype=np.float64))

    @classmethod
    def default_realsense_d435(cls, width: int = 640, height: int = 480) -> "CameraIntrinsics":
        scale_x = width / 640.0
        scale_y = height / 480.0
        return cls(
            fx=615.0 * scale_x,
            fy=615.0 * scale_y,
            cx=320.0 * scale_x,
            cy=240.0 * scale_y,
            width=width,
            height=height,
            dist_coeffs=np.zeros(5, dtype=np.float64)
        )

    def set_from_camera_info(
        self,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        width: int,
        height: int,
        dist_coeffs: Optional[Any] = None,
    ) -> None:
        """Met à jour les intrinsèques calibrées (K et D) sans écrasement lors d'un rescaling."""
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.width = int(width)
        self.height = int(height)
        if dist_coeffs is not None:
            d_arr = np.asarray(dist_coeffs, dtype=np.float64).ravel()
            if d_arr.size >= 4:
                out_d = np.zeros(5, dtype=np.float64)
                n_copy = min(5, d_arr.size)
                out_d[:n_copy] = d_arr[:n_copy]
                self.dist_coeffs = out_d

    def scale_to_resolution(self, new_width: int, new_height: int) -> None:
        """Adapte les intrinsèques courantes par homothétie tout en préservant la calibration et D."""
        if new_width <= 0 or new_height <= 0:
            return
        if new_width == self.width and new_height == self.height:
            return
        sx = float(new_width) / float(max(1, self.width))
        sy = float(new_height) / float(max(1, self.height))
        self.fx *= sx
        self.cx *= sx
        self.fy *= sy
        self.cy *= sy
        self.width = int(new_width)
        self.height = int(new_height)

    @property
    def K(self) -> np.ndarray:
        return np.array([
            [self.fx, 0.0, self.cx],
            [0.0, self.fy, self.cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

    def undistort_pixel(self, u: float, v: float) -> Tuple[float, float]:
        """Corrige la distorsion optique Brown-Conrady sur un pixel (u, v)."""
        if self.dist_coeffs is None or not np.any(np.abs(self.dist_coeffs) > 1e-8):
            return (float(u), float(v))
        pts = np.array([[[float(u), float(v)]]], dtype=np.float64)
        und = cv2.undistortPoints(pts, self.K, self.dist_coeffs, P=self.K)
        return (float(und[0, 0, 0]), float(und[0, 0, 1]))

    def pixel_to_ray(self, u: float, v: float) -> Tuple[float, float, float]:
        """Convertit des coordonnées pixel (u, v) corrigées de la distorsion en vecteur directeur unitaire 3D."""
        uu, vv = self.undistort_pixel(u, v)
        x = (uu - self.cx) / self.fx
        y = (vv - self.cy) / self.fy
        norm = math.sqrt(x * x + y * y + 1.0)
        return (x / norm, y / norm, 1.0 / norm)

    def pixel_to_3d(self, u: float, v: float, z_depth_m: float) -> Tuple[float, float, float]:
        """
        Détermine les coordonnées 3D métriques (X, Y, Z) en mètres
        dans le repère optique caméra à partir des coordonnées pixels et de la distance Z.
        """
        uu, vv = self.undistort_pixel(u, v)
        x_m = ((uu - self.cx) * z_depth_m) / self.fx
        y_m = ((vv - self.cy) * z_depth_m) / self.fy
        return (x_m, y_m, z_depth_m)

    def pixel_to_table_3d(
        self,
        u: float,
        v: float,
        p_cam_base: np.ndarray,
        R_base_cam: np.ndarray,
        table_z_base_m: float = 0.0,
    ) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
        """
        Projection RGB-only exacte par intersection rayon optique -> plan table Z = table_z_base_m
        dans `base_link`. Retourne ((Xc, Yc, Zc), (Xb, Yb, Zb)) ou None si rayon parallèle.
        """
        rx, ry, rz = self.pixel_to_ray(u, v)
        r_cam = np.array([rx, ry, rz], dtype=np.float64)
        d_base = np.asarray(R_base_cam, dtype=np.float64) @ r_cam
        if abs(float(d_base[2])) < 1e-3:
            return None
        p_cam = np.asarray(p_cam_base, dtype=np.float64).ravel()
        t = (float(table_z_base_m) - float(p_cam[2])) / float(d_base[2])
        if t < 0.05 or t > 3.0:
            return None
        p_hit_base = p_cam + t * d_base
        p_hit_cam = t * r_cam
        return (
            (float(p_hit_cam[0]), float(p_hit_cam[1]), float(p_hit_cam[2])),
            (float(p_hit_base[0]), float(p_hit_base[1]), float(p_hit_base[2])),
        )

    def project_3d_to_pixel(self, x: float, y: float, z: float) -> Tuple[int, int]:
        """Projette un point 3D métrique (X, Y, Z) dans l'espace image en pixels (u, v)."""
        if abs(z) < 1e-6:
            z = 1e-6
        u = int(round(self.cx + (self.fx * x) / z))
        v = int(round(self.cy + (self.fy * y) / z))
        return (u, v)


# ==============================================================================
# Structures de Données de Détection (Data Classes)
# ==============================================================================
@dataclass
class ShapeDetectionResult:
    """Résultat complet d'identification d'une forme géométrique."""
    shape_type: str                   # 'Cercle', 'Triangle', 'Carre', 'Rectangle', 'Pentagone', 'Hexagone', etc.
    center_px: Tuple[int, int]        # Coordonnées centroïde 2D (u, v) en pixels
    area_px: float                    # Aire en pixels carrés
    perimeter_px: float               # Périmètre en pixels
    circularity: float                # Circularité 4*pi*A / P^2 (1.0 pour un cercle parfait)
    aspect_ratio: float               # Ratio largeur / hauteur du rectangle englobant
    orientation_deg: float            # Angle principal d'orientation [-90° à +90°]
    color_name: str                   # 'Rouge', 'Vert', 'Bleu', 'Jaune', 'Orange', etc.
    color_bgr: Tuple[int, int, int]   # Couleur BGR associée pour l'affichage
    bbox_xywh: Tuple[int, int, int, int] # Boîte englobante droite (x, y, w, h)
    box_points: np.ndarray            # 4 sommets de la boîte englobante orientée (minAreaRect)
    contour: np.ndarray               # Contour brut OpenCV
    dims_mm: Tuple[float, float]      # Dimensions estimées (largeur, hauteur) en millimètres
    coord_3d_m: Tuple[float, float, float]  # Coordonnées (X, Y, Z) en mètres dans R_cam
    coord_3d_cm: Tuple[float, float, float] # Coordonnées (X, Y, Z) en centimètres dans R_cam
    confidence: float = 1.0           # Score de confiance [0.0 - 1.0]
    center_f_px: Optional[Tuple[float, float]] = None  # Centroïde sub-pixellique (u, v)

    def __post_init__(self):
        if self.center_f_px is None:
            self.center_f_px = (float(self.center_px[0]), float(self.center_px[1]))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "shape_type": self.shape_type,
            "center_px": {"u": self.center_px[0], "v": self.center_px[1]},
            "area_px": round(self.area_px, 1),
            "perimeter_px": round(self.perimeter_px, 1),
            "circularity": round(self.circularity, 3),
            "aspect_ratio": round(self.aspect_ratio, 3),
            "orientation_deg": round(self.orientation_deg, 2),
            "color_name": self.color_name,
            "bbox_xywh": list(self.bbox_xywh),
            "dims_mm": {"width": round(self.dims_mm[0], 1), "height": round(self.dims_mm[1], 1)},
            "coord_3d_cm": {
                "x": round(self.coord_3d_cm[0], 2),
                "y": round(self.coord_3d_cm[1], 2),
                "z": round(self.coord_3d_cm[2], 2)
            },
            "coord_3d_m": {
                "x": round(self.coord_3d_m[0], 4),
                "y": round(self.coord_3d_m[1], 4),
                "z": round(self.coord_3d_m[2], 4)
            },
            "confidence": round(self.confidence, 2)
        }


@dataclass
class ArucoMarkerResult:
    """Résultat de détection et estimation de pose 6D d'une mire ArUco."""
    marker_id: int
    corners_px: np.ndarray            # 4 coins 2D (4, 2)
    center_px: Tuple[int, int]        # Centroïde (u, v) en pixels
    tvec_m: np.ndarray                # Translation [X, Y, Z] en mètres dans R_cam
    tvec_cm: np.ndarray               # Translation [X, Y, Z] en cm dans R_cam
    rvec: np.ndarray                  # Vecteur de rotation de Rodrigues (3, 1)
    rmat: np.ndarray                  # Matrice de rotation 3x3
    rpy_deg: np.ndarray               # Angles d'Euler [Roll, Pitch, Yaw] en degrés
    distance_m: float                 # Distance euclidienne en mètres
    distance_cm: float                # Distance euclidienne en cm
    marker_size_m: float              # Taille physique de la mire (ex: 0.10 m = 10 cm)
    axis_endpoints_px: Dict[str, Tuple[int, int]] = field(default_factory=dict) # Projections des axes XYZ
    center_f_px: Optional[Tuple[float, float]] = None  # Centroïde sub-pixellique (u, v)

    def __post_init__(self):
        if self.center_f_px is None:
            self.center_f_px = (float(self.center_px[0]), float(self.center_px[1]))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "marker_id": int(self.marker_id),
            "center_px": {"u": self.center_px[0], "v": self.center_px[1]},
            "translation_m": {
                "x": round(float(self.tvec_m[0]), 4),
                "y": round(float(self.tvec_m[1]), 4),
                "z": round(float(self.tvec_m[2]), 4)
            },
            "translation_cm": {
                "x": round(float(self.tvec_cm[0]), 2),
                "y": round(float(self.tvec_cm[1]), 2),
                "z": round(float(self.tvec_cm[2]), 2)
            },
            "rpy_deg": {
                "roll": round(float(self.rpy_deg[0]), 2),
                "pitch": round(float(self.rpy_deg[1]), 2),
                "yaw": round(float(self.rpy_deg[2]), 2)
            },
            "distance_m": round(float(self.distance_m), 4),
            "distance_cm": round(float(self.distance_cm), 2),
            "marker_size_mm": round(self.marker_size_m * 1000.0, 1)
        }


@dataclass
class HandTrackingResult:
    """Résultat complet d'estimation de pose de main (MediaPipe / Simulation)."""
    detected: bool
    palm_center_px: Tuple[int, int]
    palm_3d_m: Tuple[float, float, float]
    palm_3d_cm: Tuple[float, float, float]
    landmarks_px: List[Tuple[int, int]]
    landmarks_3d: List[Tuple[float, float, float]]
    roll_deg: float                   # Angle d'inclinaison par rapport à la verticale STOP 0°
    pan_deg: float                    # Écart angulaire horizontal avec le centre optique
    tilt_deg: float                   # Écart angulaire vertical avec le centre optique
    normal_3d: np.ndarray             # Vecteur normal unitaire 3D de la paume
    gesture: str                      # 'STOP (Paume)', 'POING', 'INDEX', 'PINCE', etc.
    handedness: str = "Right"         # 'Right' ou 'Left'
    landmarks_3d_metric: List[Tuple[float, float, float]] = field(default_factory=list) # Coordonnées 3D métriques (X, Y, Z) en mètres
    is_synthetic: bool = False
    pitch_deg: float = 0.0            # Angle de tangage/inclinaison avant-arrière 3D de la main
    incline_deg: float = 0.0          # Angle d'inclinaison composite (pour pilotage épaule/coude)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "detected": self.detected,
            "handedness": self.handedness,
            "palm_center_px": {"u": self.palm_center_px[0], "v": self.palm_center_px[1]},
            "palm_3d_m": {
                "x": round(self.palm_3d_m[0], 4),
                "y": round(self.palm_3d_m[1], 4),
                "z": round(self.palm_3d_m[2], 4)
            },
            "palm_3d_cm": {
                "x": round(self.palm_3d_cm[0], 2),
                "y": round(self.palm_3d_cm[1], 2),
                "z": round(self.palm_3d_cm[2], 2)
            },
            "roll_deg": round(self.roll_deg, 2),
            "pan_deg": round(self.pan_deg, 2),
            "tilt_deg": round(self.tilt_deg, 2),
            "pitch_deg": round(self.pitch_deg, 2),
            "incline_deg": round(self.incline_deg, 2),
            "normal_3d": [round(float(v), 3) for v in self.normal_3d.ravel()],
            "gesture": self.gesture,
            "landmarks_3d_metric": [
                {"x": round(float(lx), 4), "y": round(float(ly), 4), "z": round(float(lz), 4)}
                for lx, ly, lz in self.landmarks_3d_metric
            ],
            "landmarks_px": [{"u": int(px), "v": int(py)} for px, py in self.landmarks_px],
            "is_synthetic": self.is_synthetic
        }

# Alias pour conformité avec la spécification du plan
HandPoseMetrics = HandTrackingResult


@dataclass
class VisionFrameResult:
    """Résultat consolidé pour une trame vidéo analysée."""
    frame_bgr: np.ndarray
    annotated_bgr: np.ndarray
    shapes: List[ShapeDetectionResult] = field(default_factory=list)
    arucos: List[ArucoMarkerResult] = field(default_factory=list)
    hand: Optional[HandTrackingResult] = None
    timestamp: float = field(default_factory=time.time)
    intrinsics: Optional[CameraIntrinsics] = None
    warning_msg: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "timestamp": self.timestamp,
            "datetime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.timestamp)),
            "resolution": {
                "width": self.frame_bgr.shape[1],
                "height": self.frame_bgr.shape[0]
            },
            "num_shapes": len(self.shapes),
            "shapes": [s.to_dict() for s in self.shapes],
            "num_arucos": len(self.arucos),
            "arucos": [a.to_dict() for a in self.arucos],
            "hand": self.hand.to_dict() if self.hand and self.hand.detected else None,
            "warning_msg": self.warning_msg
        }


# ==============================================================================
# 1. Détecteur de Formes Géométriques 2D & Couleurs HSV
# ==============================================================================
class GeometricShapeDetector:
    """
    Détecteur haute précision de formes géométriques 2D régulières et irrégulières :
    - Classification : Cercle, Triangle, Carré, Rectangle, Pentagone, Hexagone, Polygone
    - Centroïde précis par moments géométriques d'ordre 1 (m10/m00, m01/m00)
    - Orientation principale [-90° à +90°] par PCA / moments d'inertie
    - Reconnaissance robuste de couleur par masquage HSV intérieur
    - Estimation de dimensions physiques (mm) et coordonnées métriques 3D (X, Y, Z)
    """

    COLOR_DEFINITIONS = [
        ("Rouge",   (0, 60, 50),      (10, 255, 255),   (40, 40, 240)),
        ("Rouge2",  (170, 60, 50),    (180, 255, 255),  (40, 40, 240)),
        ("Orange",  (11, 70, 70),     (22, 255, 255),   (30, 140, 255)),
        ("Jaune",   (23, 70, 70),     (38, 255, 255),   (30, 230, 255)),
        ("Vert",    (39, 50, 50),     (85, 255, 255),   (50, 220, 50)),
        ("Cyan",    (86, 60, 60),     (100, 255, 255),  (230, 220, 50)),
        ("Bleu",    (101, 60, 60),    (135, 255, 255),  (240, 110, 40)),
        ("Violet",  (136, 50, 50),    (169, 255, 255),  (200, 50, 180)),
    ]

    def __init__(self, min_area: float = 450.0, max_area_ratio: float = 0.25):
        self.min_area = min_area
        self.max_area_ratio = max_area_ratio

    def detect(
        self,
        frame_bgr: np.ndarray,
        intrinsics: CameraIntrinsics,
        table_z_m: float = 0.450,
        exclude_polys: Optional[List[np.ndarray]] = None,
        cam_pose_base: Optional[Tuple[np.ndarray, np.ndarray]] = None,
        table_z_base_m: float = 0.0,
    ) -> List[ShapeDetectionResult]:
        """
        Analyse l'image et extrait toutes les formes géométriques valides.
        """
        h, w = frame_bgr.shape[:2]
        max_area = (h * w) * self.max_area_ratio
        results: List[ShapeDetectionResult] = []

        # Prétraitement : Niveaux de gris + Flou gaussien
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # Détection de contours multi-seuils (Canny + dilatation légère)
        edges = cv2.Canny(blurred, 25, 80)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        dilated = cv2.dilate(edges, kernel, iterations=1)

        # Recherche des contours avec hiérarchie complète
        contours, hierarchy = cv2.findContours(dilated, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return results

        hsv_frame = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        seen_centers: List[Tuple[int, int, float]] = []

        for idx, cnt in enumerate(contours):
            area = cv2.contourArea(cnt)
            if area < self.min_area or area > max_area:
                continue

            x, y, bw, bh = cv2.boundingRect(cnt)
            # Ignorer les bordures très fines (lignes de quadrillage ou cadre table)
            if min(bw, bh) < 16:
                continue

            # Élimination des contours collés à la bordure de l'image
            margin = 4
            if x <= margin or y <= margin or (x + bw) >= (w - margin) or (y + bh) >= (h - margin):
                continue

            # Centroïde sub-pixellique par moments spatiaux
            m = cv2.moments(cnt)
            if abs(m["m00"]) > 1e-5:
                cx_f = float(m["m10"] / m["m00"])
                cy_f = float(m["m01"] / m["m00"])
                cx = int(round(cx_f))
                cy = int(round(cy_f))
            else:
                cx_f = float(x) + 0.5 * float(bw)
                cy_f = float(y) + 0.5 * float(bh)
                cx, cy = x + bw // 2, y + bh // 2

            # Déduplication : ignorer les contours intérieurs d'un même contour épais
            is_dup = False
            for ocx, ocy, oarea in seen_centers:
                if abs(cx - ocx) <= 18 and abs(cy - ocy) <= 18:
                    is_dup = True
                    break
            if is_dup:
                continue

            # Exclusion des formes qui se trouvent dans une mire ArUco détectée
            if exclude_polys:
                in_aruco = False
                for poly in exclude_polys:
                    if cv2.pointPolygonTest(poly.astype(np.float32), (float(cx), float(cy)), False) >= 0:
                        in_aruco = True
                        break
                    # Test aussi avec la boîte englobante de la mire
                    ax1, ay1 = np.min(poly, axis=0) - 10
                    ax2, ay2 = np.max(poly, axis=0) + 10
                    if ax1 <= cx <= ax2 and ay1 <= cy <= ay2:
                        in_aruco = True
                        break
                if in_aruco:
                    continue

            # Périmètre et Circularité
            perimeter = cv2.arcLength(cnt, True)
            if perimeter < 1e-4:
                continue
            circularity = float((4.0 * math.pi * area) / (perimeter * perimeter))

            # Approximation polygonale de Ramer-Douglas-Peucker
            epsilon = 0.032 * perimeter
            approx = cv2.approxPolyDP(cnt, epsilon, True)
            num_vertices = len(approx)

            # Boîte englobante orientée (minAreaRect)
            rect = cv2.minAreaRect(cnt)
            (rx, ry), (rw, rh), r_angle = rect
            if rw < 1.0 or rh < 1.0:
                continue
            aspect_ratio = min(rw, rh) / max(rw, rh)
            box_points = cv2.boxPoints(rect).astype(np.int32)

            # 1. Classification de la forme géométrique
            shape_type = self._classify_shape(cnt, approx, num_vertices, circularity, aspect_ratio)

            # 2. Orientation principale via PCA
            orientation_deg = self._compute_pca_orientation(cnt)

            # 3. Identification de la couleur dominante
            color_name, color_bgr = self._classify_color(hsv_frame, cnt, x, y, bw, bh)

            # 4. Coordonnées métriques 3D estimées (intersection rayon-plan si pose caméra connue, sinon Z_table)
            ray_hit = None
            if cam_pose_base is not None:
                ray_hit = intrinsics.pixel_to_table_3d(
                    cx_f, cy_f, cam_pose_base[0], cam_pose_base[1], table_z_base_m=table_z_base_m
                )
            if ray_hit is not None:
                x_m, y_m, z_m = ray_hit[0]
            else:
                x_m, y_m, z_m = intrinsics.pixel_to_3d(cx_f, cy_f, table_z_m)

            # Correction de l'élargissement morphologique 3x3 (1 px par bord = 2 px) sur minAreaRect
            rw_corr = max(1.0, float(rw) - 2.0)
            rh_corr = max(1.0, float(rh) - 2.0)
            dim_w_mm = float((max(rw_corr, rh_corr) * z_m * 1000.0) / intrinsics.fx)
            dim_h_mm = float((min(rw_corr, rh_corr) * z_m * 1000.0) / intrinsics.fy)

            confidence = min(1.0, max(0.65, 0.70 + 0.30 * min(1.0, area / 5000.0)))

            res = ShapeDetectionResult(
                shape_type=shape_type,
                center_px=(cx, cy),
                area_px=float(area),
                perimeter_px=float(perimeter),
                circularity=circularity,
                aspect_ratio=float(aspect_ratio),
                orientation_deg=orientation_deg,
                color_name=color_name,
                color_bgr=color_bgr,
                bbox_xywh=(x, y, bw, bh),
                box_points=box_points,
                contour=cnt,
                dims_mm=(dim_w_mm, dim_h_mm),
                coord_3d_m=(x_m, y_m, z_m),
                coord_3d_cm=(x_m * 100.0, y_m * 100.0, z_m * 100.0),
                confidence=confidence,
                center_f_px=(cx_f, cy_f),
            )
            results.append(res)
            seen_centers.append((cx, cy, area))

        return results

    def _classify_shape(
        self,
        cnt: np.ndarray,
        approx: np.ndarray,
        num_vertices: int,
        circularity: float,
        aspect_ratio: float
    ) -> str:
        """Détermine le type géométrique précis en fonction des sommets, du cercle englobant et de l'ellipticité."""
        area = cv2.contourArea(cnt)
        (enc_x, enc_y), enc_r = cv2.minEnclosingCircle(cnt)
        enc_area = math.pi * enc_r * enc_r
        circle_ratio = (area / enc_area) if enc_area > 1e-4 else 0.0

        # Cas Ellipse : contour lisse allongé (aspect_ratio < 0.82)
        if len(cnt) >= 5 and aspect_ratio < 0.82 and circularity >= 0.55:
            try:
                ellipse = cv2.fitEllipse(cnt)
                ell_area = math.pi * (ellipse[1][0] / 2.0) * (ellipse[1][1] / 2.0)
                if ell_area > 1e-4 and 0.82 <= (area / ell_area) <= 1.18:
                    return LabelStr("Ellipse", "Ellipse")
            except Exception:
                pass

        # Cas 1 : Triangle (3 sommets)
        if num_vertices == 3:
            return LabelStr("Triangle", "Triangle")

        # Cas 2 : Quadrilatère (4 sommets) -> Carré ou Rectangle
        if num_vertices == 4:
            if aspect_ratio >= 0.86:
                return LabelStr("Square", "Carre")
            else:
                return LabelStr("Rectangle", "Rectangle")

        # Cas 3 : Pentagone (5 sommets)
        if num_vertices == 5:
            if circle_ratio >= 0.92 and aspect_ratio >= 0.90:
                return LabelStr("Circle", "Cercle")
            return LabelStr("Pentagon", "Pentagone")

        # Cas 4 : Hexagone (6 sommets)
        if num_vertices == 6:
            if circle_ratio >= 0.92 and aspect_ratio >= 0.90:
                return LabelStr("Circle", "Cercle")
            return LabelStr("Hexagon", "Hexagone")

        # Cas 5 : Cercle / Disque (forte concordance avec cercle englobant)
        if circle_ratio >= 0.88 and aspect_ratio >= 0.80:
            return LabelStr("Circle", "Cercle")
        elif aspect_ratio < 0.65:
            return LabelStr("Rectangle", "Rectangle")
        else:
            return LabelStr(f"Polygon ({num_vertices} vertices)", f"Polygone ({num_vertices} sommets)")

    def _compute_pca_orientation(self, cnt: np.ndarray) -> float:
        """
        Calcule l'angle d'inclinaison principal θ dans l'intervalle [-90°, +90°]
        par Analyse en Composantes Principales (PCA) sur les points du contour.
        """
        pts = cnt.reshape(-1, 2).astype(np.float64)
        if len(pts) < 5:
            return 0.0

        # Centre de gravité
        mean = np.mean(pts, axis=0)
        pts_centered = pts - mean

        # Matrice de covariance et vecteurs propres
        cov = np.dot(pts_centered.T, pts_centered) / len(pts)
        eigenvalues, eigenvectors = np.linalg.eigh(cov)

        # Le vecteur propre associé à la plus grande valeur propre donne l'axe principal
        major_idx = np.argmax(eigenvalues)
        major_axis = eigenvectors[:, major_idx]

        angle_rad = math.atan2(major_axis[1], major_axis[0])
        angle_deg = math.degrees(angle_rad)

        # Normalisation dans l'intervalle [-90°, +90°]
        while angle_deg > 90.0:
            angle_deg -= 180.0
        while angle_deg < -90.0:
            angle_deg += 180.0

        return float(angle_deg)

    def _classify_color(
        self,
        hsv_frame: np.ndarray,
        cnt: np.ndarray,
        x: int, y: int, w: int, h: int
    ) -> Tuple[str, Tuple[int, int, int]]:
        """
        Évalue la couleur dominante à l'intérieur du contour sans être perturbé par les bordures.
        Utilise la moyenne circulaire directionnelle pour la teinte (Hue) afin d'éviter les erreurs sur le rouge.
        """
        mask = np.zeros(hsv_frame.shape[:2], dtype=np.uint8)
        cv2.drawContours(mask, [cnt], -1, 255, -1)

        # Érosion du masque pour échantillonner uniquement le cœur de l'objet
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask_eroded = cv2.erode(mask, kernel, iterations=2)
        if cv2.countNonZero(mask_eroded) > 20:
            eval_mask = mask_eroded
        else:
            eval_mask = mask

        h_vals = hsv_frame[:, :, 0][eval_mask > 0]
        s_vals = hsv_frame[:, :, 1][eval_mask > 0]
        v_vals = hsv_frame[:, :, 2][eval_mask > 0]

        if len(h_vals) == 0:
            return (LabelStr("Object", "Objet"), (0, 215, 255))

        s_mean = float(np.mean(s_vals))
        v_mean = float(np.mean(v_vals))

        # Cas Achromatiques : Noir, Blanc, Gris
        if v_mean < 45.0:
            return (LabelStr("Black", "Noir"), (25, 25, 25))
        if s_mean < 45.0:
            if v_mean > 175.0:
                return (LabelStr("White", "Blanc"), (240, 240, 240))
            else:
                return (LabelStr("Gray", "Gris"), (130, 130, 130))

        # Moyenne circulaire de la teinte Hue (angle [0, 180[ -> [0, 360[)
        # Empêche qu'un mélange de pixels rouge (H~2 et H~178) ne soit moyenné en H~90 (Cyan) !
        angles_rad = h_vals.astype(np.float64) * (2.0 * math.pi / 180.0)
        mean_sin = float(np.mean(np.sin(angles_rad)))
        mean_cos = float(np.mean(np.cos(angles_rad)))
        mean_angle = math.atan2(mean_sin, mean_cos)
        if mean_angle < 0.0:
            mean_angle += 2.0 * math.pi
        h_mean = (mean_angle * 180.0 / (2.0 * math.pi)) % 180.0

        COLOR_EN_MAP = {
            "Rouge": "Red",
            "Orange": "Orange",
            "Jaune": "Yellow",
            "Vert": "Green",
            "Cyan": "Cyan",
            "Bleu": "Blue",
            "Violet": "Purple",
            "Noir": "Black",
            "Blanc": "White",
            "Gris": "Gray",
            "Objet": "Object"
        }

        # Cas Chromatiques (Teinte H)
        for name, lower, upper, bgr in self.COLOR_DEFINITIONS:
            if lower[0] <= h_mean <= upper[0]:
                actual_name = "Rouge" if "Rouge" in name else name
                en_name = COLOR_EN_MAP.get(actual_name, actual_name)
                return (LabelStr(en_name, actual_name), bgr)

        return (LabelStr("Object", "Objet"), (0, 215, 255))


# ==============================================================================
# 2. Détecteur ArUco & Estimation de Pose 6D (solvePnP)
# ==============================================================================
class ArucoCalibrationDetector:
    """
    Détecteur & Estimateur de Pose 6D de Mires ArUco pour la calibration Hand-Eye UR3e :
    - Support de plusieurs dictionnaires (par défaut DICT_5X5_1000 pour marqueur #582)
    - Résolution de pose 6D via cv2.solvePnP (IPPE_SQUARE)
    - Calcul de translation métrique [X, Y, Z] dans le repère caméra
    - Angles de Roll, Pitch, Yaw
    - Projection géométrique des 3 axes 3D (X: Rouge, Y: Vert, Z: Bleu)
    """

    AUTO_DETECT_ID = -1

    SUPPORTED_DICTIONARIES = {
        "Auto-Detect (All)": AUTO_DETECT_ID,
        "DICT_5X5_1000 (#582)": cv2.aruco.DICT_5X5_1000,
        "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
        "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
        "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
        "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
        "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
        "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
        "DICT_APRILTAG_36h11": cv2.aruco.DICT_APRILTAG_36h11,
    }

    def __init__(
        self,
        dict_id: int = cv2.aruco.DICT_5X5_1000,
        marker_size_m: float = 0.100,  # 100 mm = 10 cm par défaut
        auto_detect: bool = False
    ):
        self.auto_detect: bool = bool(auto_detect) or (dict_id == self.AUTO_DETECT_ID)
        self.dict_id: int = cv2.aruco.DICT_5X5_1000 if dict_id == self.AUTO_DETECT_ID else dict_id
        self.marker_size_m: float = marker_size_m
        self.aruco_params = create_aruco_detector_parameters()
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        # Cache des détecteurs par dictionnaire pour éviter toute réallocation à 30 FPS
        self._detectors_cache: Dict[int, Tuple[str, Any]] = {}
        for name, d_id in self.SUPPORTED_DICTIONARIES.items():
            if d_id == self.AUTO_DETECT_ID:
                continue
            try:
                d_obj = cv2.aruco.getPredefinedDictionary(d_id)
                self._detectors_cache[d_id] = (name, cv2.aruco.ArucoDetector(d_obj, self.aruco_params))
            except Exception:
                pass

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(self.dict_id)
        self.detected_dict_name: str = self._dict_id_to_name(self.dict_id)
        self._auto_miss_counter: int = 0

        # Modèle 3D canonique du marqueur (4 coins sur le plan Z=0)
        half_s = self.marker_size_m / 2.0
        self.obj_pts = np.array([
            [-half_s,  half_s, 0.0],
            [ half_s,  half_s, 0.0],
            [ half_s, -half_s, 0.0],
            [-half_s, -half_s, 0.0]
        ], dtype=np.float32)

    def _dict_id_to_name(self, dict_id: int) -> str:
        for name, d_id in self.SUPPORTED_DICTIONARIES.items():
            if d_id == dict_id and d_id != self.AUTO_DETECT_ID:
                return name
        return f"DICT_{dict_id}"

    def set_dictionary(self, dict_id: int):
        """Met à jour le dictionnaire ArUco actif (ou active l'Auto-Detect si AUTO_DETECT_ID)."""
        if dict_id == self.AUTO_DETECT_ID:
            self.auto_detect = True
            self._auto_miss_counter = 0
            return
        self.auto_detect = False
        self.dict_id = dict_id
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        self.detected_dict_name = self._dict_id_to_name(dict_id)
        if dict_id not in self._detectors_cache:
            self._detectors_cache[dict_id] = (
                self.detected_dict_name,
                cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params),
            )

    def set_marker_size(self, size_m: float):
        """Met à jour la taille physique de la mire (en mètres)."""
        self.marker_size_m = max(0.010, size_m)
        half_s = self.marker_size_m / 2.0
        self.obj_pts = np.array([
            [-half_s,  half_s, 0.0],
            [ half_s,  half_s, 0.0],
            [ half_s, -half_s, 0.0],
            [-half_s, -half_s, 0.0]
        ], dtype=np.float32)

    def detect(
        self,
        frame_bgr: np.ndarray,
        intrinsics: CameraIntrinsics
    ) -> List[ArucoMarkerResult]:
        """
        Détecte les mires ArUco et calcule la pose 6D exacte (solvePnP) pour chacune.
        En mode auto_detect, essaie d'abord le dictionnaire verrouillé puis balaie
        les autres dictionnaires courants et se verrouille automatiquement sur le premier trouvé.
        """
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        active_entry = self._detectors_cache.get(self.dict_id)
        if active_entry is not None:
            _, detector = active_entry
        else:
            detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        corners, ids, _ = detector.detectMarkers(gray)

        # Balayage multi-dictionnaires si Auto-Detect actif et aucun marqueur trouvé sur le dict verrouillé
        if (ids is None or len(ids) == 0) and self.auto_detect:
            if self._auto_miss_counter % 3 == 0:
                for cand_id, (cand_name, cand_det) in self._detectors_cache.items():
                    if cand_id == self.dict_id:
                        continue
                    c_corners, c_ids, _ = cand_det.detectMarkers(gray)
                    if c_ids is not None and len(c_ids) > 0:
                        corners, ids = c_corners, c_ids
                        self.dict_id = cand_id
                        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cand_id)
                        self.detected_dict_name = cand_name
                        self._auto_miss_counter = 0
                        break
                else:
                    self._auto_miss_counter += 1
            else:
                self._auto_miss_counter += 1
        elif ids is not None and len(ids) > 0:
            self._auto_miss_counter = 0

        results: List[ArucoMarkerResult] = []
        if ids is None or len(ids) == 0:
            return results

        K = intrinsics.K
        dist_coeffs = intrinsics.dist_coeffs

        ids_flat = np.ravel(ids)
        for i, c in enumerate(corners):
            marker_id = int(ids_flat[i])
            corner_pts = c[0]  # shape (4, 2)

            # Centroïde sub-pixellique exact + arrondi pour affichage HUD
            cx_f = float(corner_pts[:, 0].mean())
            cy_f = float(corner_pts[:, 1].mean())
            cx = int(round(cx_f))
            cy = int(round(cy_f))

            # Estimation de Pose 6D via solvePnPGeneric (IPPE_SQUARE) + raffinement Levenberg-Marquardt
            success, rvec, tvec = False, None, None
            c_pts_f32 = corner_pts.astype(np.float32)
            try:
                if hasattr(cv2, "solvePnPGeneric"):
                    n_sol, rvecs, tvecs, reproj_errs = cv2.solvePnPGeneric(
                        self.obj_pts,
                        c_pts_f32,
                        K,
                        dist_coeffs,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE,
                    )
                    if n_sol and len(tvecs) > 0:
                        best_idx = 0
                        best_err = float("inf")
                        for k_idx in range(len(tvecs)):
                            if float(tvecs[k_idx].ravel()[2]) <= 0.01:
                                continue
                            err_k = float(reproj_errs[k_idx].ravel()[0]) if reproj_errs is not None else 0.0
                            if err_k < best_err:
                                best_err = err_k
                                best_idx = k_idx
                        rvec = rvecs[best_idx]
                        tvec = tvecs[best_idx]
                        success = True
                        if hasattr(cv2, "solvePnPRefineLM"):
                            rvec, tvec = cv2.solvePnPRefineLM(
                                self.obj_pts, c_pts_f32, K, dist_coeffs, rvec, tvec
                            )
                if not success:
                    success, rvec, tvec = cv2.solvePnP(
                        self.obj_pts,
                        c_pts_f32,
                        K,
                        dist_coeffs,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE,
                    )
            except Exception:
                success, rvec, tvec = False, None, None

            if not success or tvec is None:
                continue

            tvec_m = tvec.ravel().astype(np.float64)
            tvec_cm = tvec_m * 100.0
            distance_m = float(np.linalg.norm(tvec_m))
            distance_cm = distance_m * 100.0

            # Matrice de rotation 3x3 et Angles d'Euler (Roll, Pitch, Yaw)
            rmat, _ = cv2.Rodrigues(rvec)
            roll_deg, pitch_deg, yaw_deg = self._rotation_matrix_to_rpy(rmat)
            rpy_deg = np.array([roll_deg, pitch_deg, yaw_deg], dtype=np.float64)

            # Projection des 3 axes 3D dans le plan image pour le HUD
            axis_len = self.marker_size_m * 0.75
            axes_3d = np.array([
                [0.0, 0.0, 0.0],
                [axis_len, 0.0, 0.0],
                [0.0, axis_len, 0.0],
                [0.0, 0.0, axis_len]
            ], dtype=np.float32)

            proj_pts, _ = cv2.projectPoints(axes_3d, rvec, tvec, K, dist_coeffs)
            proj_pts = proj_pts.reshape(-1, 2)
            axis_endpoints = {
                "origin": (int(round(proj_pts[0][0])), int(round(proj_pts[0][1]))),
                "x_axis": (int(round(proj_pts[1][0])), int(round(proj_pts[1][1]))),
                "y_axis": (int(round(proj_pts[2][0])), int(round(proj_pts[2][1]))),
                "z_axis": (int(round(proj_pts[3][0])), int(round(proj_pts[3][1])))
            }

            res = ArucoMarkerResult(
                marker_id=marker_id,
                corners_px=corner_pts,
                center_px=(cx, cy),
                tvec_m=tvec_m,
                tvec_cm=tvec_cm,
                rvec=rvec,
                rmat=rmat,
                rpy_deg=rpy_deg,
                distance_m=distance_m,
                distance_cm=distance_cm,
                marker_size_m=self.marker_size_m,
                axis_endpoints_px=axis_endpoints,
                center_f_px=(cx_f, cy_f),
            )
            results.append(res)

        return results

    @staticmethod
    def _rotation_matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
        """Convertit une matrice de rotation 3x3 en angles Roll, Pitch, Yaw (degrés)."""
        sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        singular = sy < 1e-6
        if not singular:
            roll = math.atan2(R[2, 1], R[2, 2])
            pitch = math.atan2(-R[2, 0], sy)
            yaw = math.atan2(R[1, 0], R[0, 0])
        else:
            roll = math.atan2(-R[1, 2], R[1, 1])
            pitch = math.atan2(-R[2, 0], sy)
            yaw = 0.0

        return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


# ==============================================================================
# 3. Détecteur de Main & Estimation d'Inclinaison (MediaPipe / Synthétique)
# ==============================================================================
class HandTrackingDetector:
    """
    Module de suivi de la main par MediaPipe Hands (21 landmarks 3D) :
    - Centre de la paume (moyenne du poignet 0 et des MCPs 5, 9, 17)
    - Axe directeur de la main (Poignet -> Majeur MCP)
    - Calcul de l'angle de roulis e_θ par rapport au vecteur vertical « STOP 0° »
    - Vecteur normal 3D de la paume
    - Déviation angulaire Pan (X) et Tilt (Y) depuis le centre optique
    - Reconnaissance de geste (STOP, POING, INDEX, etc.)
    """

    def __init__(
        self,
        min_detection_confidence: float = 0.5,
        min_tracking_confidence: float = 0.5,
        model_complexity: int = 0,
        max_num_hands: int = 1
    ):
        self.smoother_roll = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=3.5)
        self.smoother_pan = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=3.0)
        self.smoother_tilt = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=3.0)
        self.smoother_pitch = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=3.0)
        self.smoother_incline = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=3.5)
        self.smoother_u = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=6.0)
        self.smoother_v = AdaptiveAngleSmoother(alpha_slow=0.35, alpha_fast=0.85, vel_thresh=6.0)
        self.model_complexity = model_complexity
        self.max_num_hands = max_num_hands
        self.mp_hands = None
        if MEDIAPIPE_AVAILABLE:
            try:
                self.mp_hands = mp.solutions.hands.Hands(
                    static_image_mode=False,
                    max_num_hands=max_num_hands,
                    min_detection_confidence=min_detection_confidence,
                    min_tracking_confidence=min_tracking_confidence,
                    model_complexity=model_complexity
                )
            except Exception:
                self.mp_hands = None

    def detect(
        self,
        frame_bgr: np.ndarray,
        intrinsics: CameraIntrinsics,
        synthetic_landmarks: Optional[List[Tuple[float, float, float]]] = None,
        is_mirrored: bool = False,
        flip_handedness: Optional[bool] = None
    ) -> Optional[HandTrackingResult]:
        """
        Détecte la main présente sur l'image ou injecte les landmarks synthétiques.
        Gère la correction de chiralité (Right/Left) liée à la perspective miroir/selfie de MediaPipe.
        """
        h, w = frame_bgr.shape[:2]
        cx_opt, cy_opt = intrinsics.cx, intrinsics.cy

        landmarks_norm: Optional[List[Tuple[float, float, float]]] = None
        handedness = "Right"
        is_synthetic = False

        if synthetic_landmarks is not None and len(synthetic_landmarks) == 21:
            landmarks_norm = synthetic_landmarks
            is_synthetic = True
            base_handedness = "Right"
            if flip_handedness is True:
                handedness = "Left"
            else:
                handedness = base_handedness
        elif self.mp_hands is not None:
            try:
                if len(frame_bgr.shape) == 2 or frame_bgr.shape[2] == 1:
                    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_GRAY2RGB)
                else:
                    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                # Recommended MediaPipe optimization: pass by reference read-only
                rgb.flags.writeable = False
                res = self.mp_hands.process(rgb)
                rgb.flags.writeable = True

                if res.multi_hand_landmarks and len(res.multi_hand_landmarks) > 0:
                    # Select dominant hand by span
                    best_lms = res.multi_hand_landmarks[0].landmark
                    best_label = "Right"
                    if hasattr(res, "multi_handedness") and res.multi_handedness:
                        best_label = res.multi_handedness[0].classification[0].label
                    if len(res.multi_hand_landmarks) > 1:
                        max_span = 0.0
                        for idx_h, h_cand in enumerate(res.multi_hand_landmarks):
                            span = abs(h_cand.landmark[9].x - h_cand.landmark[0].x) + abs(h_cand.landmark[9].y - h_cand.landmark[0].y)
                            if span > max_span:
                                max_span = span
                                best_lms = h_cand.landmark
                                if hasattr(res, "multi_handedness") and len(res.multi_handedness) > idx_h:
                                    best_label = res.multi_handedness[idx_h].classification[0].label

                    landmarks_norm = [(lm.x, lm.y, lm.z) for lm in best_lms]

                    # Chirality (Left vs Right) correction:
                    # MediaPipe Hands assumes a front-facing selfie camera (horizontally mirrored).
                    # - If is_mirrored is True (selfie mode), input image matches MediaPipe's mirror expectation;
                    #   thus best_label directly corresponds to the true physical hand.
                    # - If is_mirrored is False (standard camera), MediaPipe predicts physical Right as 'Left',
                    #   so we invert the label to restore true physical handedness.
                    if is_mirrored:
                        auto_handedness = best_label
                    else:
                        auto_handedness = "Right" if best_label == "Left" else "Left"

                    # Manual inversion toggle override (e.g. from UI checkbox)
                    if flip_handedness is True:
                        handedness = "Right" if auto_handedness == "Left" else "Left"
                    else:
                        handedness = auto_handedness
            except Exception:
                landmarks_norm = None

        if landmarks_norm is None or len(landmarks_norm) != 21:
            self.smoother_roll.reset()
            self.smoother_pan.reset()
            self.smoother_tilt.reset()
            self.smoother_pitch.reset()
            self.smoother_incline.reset()
            self.smoother_u.reset()
            self.smoother_v.reset()
            return None

        # Points 2D pixels et 3D caméra
        pts_px = [(int(round(lm[0] * w)), int(round(lm[1] * h))) for lm in landmarks_norm]
        pts_3d = np.array([[lm[0] * w, lm[1] * h, lm[2] * w] for lm in landmarks_norm], dtype=np.float64)

        # Centre de la paume (points 0:Poignet, 5:Index MCP, 9:Majeur MCP, 17:Auriculaire MCP)
        palm_indices = [0, 5, 9, 17]
        u_p = float(np.mean([pts_3d[i, 0] for i in palm_indices]))
        v_p = float(np.mean([pts_3d[i, 1] for i in palm_indices]))

        # Axe directeur de la main (du Poignet 0 vers le Majeur MCP 9)
        v_dir = pts_3d[9] - pts_3d[0]
        dx_hand = float(v_dir[0])
        dy_hand = float(v_dir[1])

        # Angle de Roulis in-plane par rapport à la verticale de référence "STOP 0°" (vers le haut : dx=0, dy<0)
        roll_rad = math.atan2(dx_hand, -dy_hand)
        roll_deg = math.degrees(roll_rad)

        # Déviations visuelles Pan/Tilt par rapport au centre optique
        pan_err_px = u_p - cx_opt
        tilt_err_px = v_p - cy_opt
        pan_deg = math.degrees(math.atan2(pan_err_px, intrinsics.fx))
        tilt_deg = math.degrees(math.atan2(tilt_err_px, intrinsics.fy))

        # Vecteur normal 3D de la paume
        v_across = pts_3d[17] - pts_3d[5]
        normal_3d = np.cross(v_dir, v_across)
        n_norm = np.linalg.norm(normal_3d)
        if n_norm > 1e-6:
            normal_3d = normal_3d / n_norm
        else:
            normal_3d = np.array([0.0, 0.0, -1.0])

        # Tangage 3D et inclinaison composite de la main
        pitch_rad = math.atan2(float(normal_3d[1]), -float(normal_3d[2]))
        pitch_deg = math.degrees(pitch_rad)
        incline_deg = roll_deg if abs(roll_deg) > abs(tilt_deg) else tilt_deg

        # Filtrage temporel adaptatif (anti-saccade) sur flux réel
        if not is_synthetic:
            roll_deg = self.smoother_roll.filter(roll_deg)
            pan_deg = self.smoother_pan.filter(pan_deg)
            tilt_deg = self.smoother_tilt.filter(tilt_deg)
            pitch_deg = self.smoother_pitch.filter(pitch_deg)
            incline_deg = self.smoother_incline.filter(incline_deg)
            u_p_s = self.smoother_u.filter(u_p)
            v_p_s = self.smoother_v.filter(v_p)
            palm_px = (int(round(u_p_s)), int(round(v_p_s)))
        else:
            self.smoother_roll.reset()
            self.smoother_pan.reset()
            self.smoother_tilt.reset()
            self.smoother_pitch.reset()
            self.smoother_incline.reset()
            self.smoother_u.reset()
            self.smoother_v.reset()
            palm_px = (int(round(u_p)), int(round(v_p)))

        # Estimation de la distance Z et coordonnées 3D métriques
        # Taille moyenne de la paume ~ 8.5 cm
        palm_width_px = max(15.0, float(np.linalg.norm(pts_3d[17, :2] - pts_3d[5, :2])))
        est_z_m = float(np.clip((0.085 * intrinsics.fx) / palm_width_px, 0.25, 1.20))
        x_m, y_m, z_m = intrinsics.pixel_to_3d(palm_px[0], palm_px[1], est_z_m)

        # Coordonnées 3D métriques de chaque landmark
        lms_metric: List[Tuple[float, float, float]] = []
        for lm in landmarks_norm:
            lx, ly, _ = intrinsics.pixel_to_3d(lm[0] * w, lm[1] * h, est_z_m)
            lz = est_z_m + float(lm[2]) * 0.10
            lms_metric.append((lx, ly, lz))

        # Classification du geste
        gesture = self._classify_gesture(pts_px)

        return HandTrackingResult(
            detected=True,
            palm_center_px=palm_px,
            palm_3d_m=(x_m, y_m, z_m),
            palm_3d_cm=(x_m * 100.0, y_m * 100.0, z_m * 100.0),
            landmarks_px=pts_px,
            landmarks_3d=landmarks_norm,
            roll_deg=roll_deg,
            pan_deg=pan_deg,
            tilt_deg=tilt_deg,
            normal_3d=normal_3d,
            gesture=gesture,
            handedness=handedness,
            landmarks_3d_metric=lms_metric,
            is_synthetic=is_synthetic,
            pitch_deg=pitch_deg,
            incline_deg=incline_deg
        )

    def _classify_gesture(self, pts_px: List[Tuple[int, int]]) -> str:
        """Détecte les postures de base : STOP (Paume), POING, INDEX, PINCE."""
        # Comparaison de la distance des bouts de doigts au poignet par rapport aux articulations PIP
        wrist = pts_px[0]

        def dist(p1, p2):
            return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

        # Doigts ouverts si bout plus éloigné du poignet que son articulation intermédiaire
        index_open = dist(pts_px[8], wrist) > dist(pts_px[6], wrist) * 1.15
        middle_open = dist(pts_px[12], wrist) > dist(pts_px[10], wrist) * 1.15
        ring_open = dist(pts_px[16], wrist) > dist(pts_px[14], wrist) * 1.15
        pinky_open = dist(pts_px[20], wrist) > dist(pts_px[18], wrist) * 1.15

        open_count = sum([index_open, middle_open, ring_open, pinky_open])

        # Pince : Pouce (4) et Index (8) très proches
        if dist(pts_px[4], pts_px[8]) < 35.0:
            return LabelStr("PINCH (Grip)", "PINCE (Grip)")

        if open_count >= 4:
            return LabelStr("STOP (Open Palm)", "STOP (Paume Ouverte)")
        elif open_count == 0:
            return LabelStr("FIST (Closed Hand)", "POING (Ferme)")
        elif index_open and open_count == 1:
            return LabelStr("POINTING (Index)", "INDEX (Pointage)")
        elif index_open and middle_open and open_count == 2:
            return LabelStr("PEACE (V)", "VICTOIRE (V)")

        return LabelStr("OPEN HAND", "MAIN ACTIVE")


# ==============================================================================
# 4. Générateur de Mire Synthétique Animée de Test
# ==============================================================================
class SyntheticVisionScene:
    """
    Génère un flux d'images virtuelles de simulation photoréaliste intégrant :
    - Le vrai marqueur ArUco #582 (5x5) avec bordure blanche pour calibration
    - Des formes géométriques colorées (Triangle Rouge, Carré Jaune, Rectangle Vert, Cercle Bleu, Pentagone Orange)
    - Une main virtuelle animée avec squelette 21 landmarks et angle de roulis oscillant
    - Une grille de perspective simulant la table de travail UR3e
    """

    def __init__(self, aruco_dict_id: int = cv2.aruco.DICT_5X5_1000):
        self.t = 0.0
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(aruco_dict_id)

    def generate_frame(self, width: int = 640, height: int = 480) -> Tuple[np.ndarray, List[Tuple[float, float, float]]]:
        self.t += 0.04
        img = np.zeros((height, width, 3), dtype=np.uint8)

        # Fond dégradé studio sombre
        for y in range(height):
            c_val = int(22 + 28 * (y / height))
            img[y, :] = (c_val, c_val + 4, c_val + 14)

        # Table de travail UR3e en perspective
        table_top_y = 190
        cv2.rectangle(img, (35, table_top_y), (width - 35, height - 35), (42, 48, 58), -1)
        cv2.rectangle(img, (35, table_top_y), (width - 35, height - 35), (68, 78, 92), 2)

        # Quadrillage perspective de la table
        for gx in range(50, width - 40, 70):
            cv2.line(img, (gx, table_top_y), (gx, height - 35), (55, 62, 72), 1)
        for gy in range(table_top_y + 30, height - 35, 45):
            cv2.line(img, (35, gy), (width - 35, gy), (55, 62, 72), 1)

        # --- A. Vrai Marqueur ArUco #582 avec bordure blanche ---
        marker_size_px = 96
        target_cx = int(145 + 25 * math.sin(self.t * 0.6))
        target_cy = int(350 + 15 * math.cos(self.t * 0.6))
        try:
            marker_raw = cv2.aruco.generateImageMarker(self.aruco_dict, 582, marker_size_px)
            # Bordure blanche essentielle pour détection robuste
            marker_pad = cv2.copyMakeBorder(marker_raw, 16, 16, 16, 16, cv2.BORDER_CONSTANT, value=255)
            marker_bgr = cv2.cvtColor(marker_pad, cv2.COLOR_GRAY2BGR)
            mw, mh = marker_bgr.shape[1], marker_bgr.shape[0]

            x1 = max(35, target_cx - mw // 2)
            y1 = max(table_top_y, target_cy - mh // 2)
            x2 = min(width - 35, x1 + mw)
            y2 = min(height - 35, y1 + mh)

            img[y1:y2, x1:x2] = marker_bgr[:(y2 - y1), :(x2 - x1)]
        except Exception:
            pass

        # --- B. Formes Géométriques Colorées ---
        # 1. Triangle Rouge (incliné à ~45°)
        tri_cx, tri_cy = 280, 245
        r_tri = 38
        pts_tri = np.array([
            [tri_cx, tri_cy - r_tri],
            [int(tri_cx - r_tri * 0.866), int(tri_cy + r_tri * 0.5)],
            [int(tri_cx + r_tri * 0.866), int(tri_cy + r_tri * 0.5)]
        ], dtype=np.int32)
        cv2.drawContours(img, [pts_tri], -1, (40, 40, 235), -1)
        cv2.drawContours(img, [pts_tri], -1, (10, 10, 180), 2)

        # 2. Carré Jaune (incliné à ~15°)
        sq_cx, sq_cy = 380, 255
        sq_size = 46
        rect_sq = ((sq_cx, sq_cy), (sq_size, sq_size), 15.0)
        box_sq = cv2.boxPoints(rect_sq).astype(np.int32)
        cv2.drawContours(img, [box_sq], -1, (30, 225, 255), -1)
        cv2.drawContours(img, [box_sq], -1, (20, 180, 210), 2)

        # 3. Rectangle Vert
        rect_cx, rect_cy = 280, 360
        rect_geo = ((rect_cx, rect_cy), (76, 42), -22.0)
        box_rect = cv2.boxPoints(rect_geo).astype(np.int32)
        cv2.drawContours(img, [box_rect], -1, (45, 215, 55), -1)
        cv2.drawContours(img, [box_rect], -1, (30, 160, 40), 2)

        # 4. Cercle Bleu
        circ_cx, circ_cy = 385, 365
        cv2.circle(img, (circ_cx, circ_cy), 32, (240, 120, 40), -1)
        cv2.circle(img, (circ_cx, circ_cy), 32, (190, 85, 20), 2)

        # --- C. Main Virtuelle Animée (Posture STOP avec Roulis variable) ---
        hand_cx_norm = 0.72 + 0.08 * math.sin(self.t * 0.65)
        hand_cy_norm = 0.52 + 0.06 * math.cos(self.t * 0.50)
        roll_angle_rad = math.radians(24.0 * math.sin(self.t * 0.85))

        synthetic_landmarks = self._compute_virtual_hand_landmarks(hand_cx_norm, hand_cy_norm, roll_angle_rad)

        # Dessin de la main virtuelle sur l'image brute de simulation
        h_pts_px = [(int(round(lm[0] * width)), int(round(lm[1] * height))) for lm in synthetic_landmarks]
        for i1, i2 in HAND_CONNECTIONS:
            cv2.line(img, h_pts_px[i1], h_pts_px[i2], (140, 180, 140), 2, cv2.LINE_AA)
        for p in h_pts_px:
            cv2.circle(img, p, 3, (210, 235, 255), -1, cv2.LINE_AA)

        return img, synthetic_landmarks

    def _compute_virtual_hand_landmarks(
        self, cx: float, cy: float, roll_rad: float
    ) -> List[Tuple[float, float, float]]:
        """Génère les coordonnées 3D normalisées d'une main humaine en posture STOP."""
        # Modèle de base normalisé
        base_model = [
            (0.0, 0.12, 0.0),      # 0: Poignet
            (-0.04, 0.09, -0.01),  # 1: Pouce CMC
            (-0.07, 0.06, -0.02),  # 2: Pouce MCP
            (-0.09, 0.03, -0.02),  # 3: Pouce IP
            (-0.11, 0.01, -0.02),  # 4: Pouce TIP
            (-0.03, 0.01, 0.0),    # 5: Index MCP
            (-0.04, -0.05, 0.0),   # 6: Index PIP
            (-0.04, -0.09, 0.0),   # 7: Index DIP
            (-0.04, -0.13, 0.0),   # 8: Index TIP
            (0.0, 0.0, 0.0),       # 9: Majeur MCP
            (0.0, -0.06, 0.0),     # 10: Majeur PIP
            (0.0, -0.11, 0.0),     # 11: Majeur DIP
            (0.0, -0.15, 0.0),     # 12: Majeur TIP
            (0.03, 0.01, 0.0),     # 13: Annulaire MCP
            (0.04, -0.05, 0.0),    # 14: Annulaire PIP
            (0.04, -0.09, 0.0),    # 15: Annulaire DIP
            (0.04, -0.13, 0.0),    # 16: Annulaire TIP
            (0.06, 0.03, 0.0),     # 17: Auriculaire MCP
            (0.07, -0.03, 0.0),    # 18: Auriculaire PIP
            (0.08, -0.06, 0.0),    # 19: Auriculaire DIP
            (0.08, -0.09, 0.0),    # 20: Auriculaire TIP
        ]

        cos_r = math.cos(roll_rad)
        sin_r = math.sin(roll_rad)

        result: List[Tuple[float, float, float]] = []
        for bx, by, bz in base_model:
            # Rotation autour de l'axe Z (roulis)
            rx = bx * cos_r - by * sin_r
            ry = bx * sin_r + by * cos_r
            result.append((cx + rx, cy + ry, bz))

        return result


# ==============================================================================
# 5. Moteur d'Incrustation Graphique & HUD Visuel Haute Lisibilité
# ==============================================================================
class VisionOverlayRenderer:
    """
    Rend l'image finale augmentée avec toutes les métriques de vision :
    - Boîtes, centroïdes (u, v) et orientation des formes géométriques
    - Repère 3D XYZ, ID et coordonnées métriques (X, Y, Z) des mires ArUco
    - Squelette 21 landmarks, orientation et angle de roulis STOP 0° de la main
    - Repère optique caméra au centre et réticule
    - Tableau récapitulatif des coordonnées en superposition HUD
    """

    @staticmethod
    def _draw_semi_transparent_rect(img: np.ndarray, x: int, y: int, w: int, h: int, color_bgr: Tuple[int, int, int], alpha: float = 0.84):
        """Rendu ultra-rapide par ROI locale évitant la copie et le mélange de l'image entière."""
        img_h, img_w = img.shape[:2]
        x1 = max(0, min(img_w - 1, x))
        y1 = max(0, min(img_h - 1, y))
        x2 = max(0, min(img_w, x + w))
        y2 = max(0, min(img_h, y + h))
        if x2 <= x1 or y2 <= y1:
            return
        sub = img[y1:y2, x1:x2]
        sub_overlay = sub.copy()
        cv2.rectangle(sub_overlay, (0, 0), (x2 - x1, y2 - y1), color_bgr, -1)
        cv2.addWeighted(sub_overlay, alpha, sub, 1.0 - alpha, 0, sub)

    @classmethod
    def render_overlay(
        cls,
        frame_bgr: np.ndarray,
        shapes: List[ShapeDetectionResult],
        arucos: List[ArucoMarkerResult],
        hand: Optional[HandTrackingResult],
        intrinsics: CameraIntrinsics,
        show_grid: bool = False,
        show_crosshair: bool = True,
        show_hud_table: bool = True,
        warning_msg: Optional[str] = None
    ) -> np.ndarray:
        out = frame_bgr.copy()
        h, w = out.shape[:2]
        cx, cy = int(intrinsics.cx), int(intrinsics.cy)

        # 1. Grille Optique
        if show_grid:
            grid_col = (52, 60, 70)
            for x in range(0, w, 50):
                cv2.line(out, (x, 0), (x, h), grid_col, 1)
            for y in range(0, h, 50):
                cv2.line(out, (0, y), (w, y), grid_col, 1)

        # 2. Repère Optique Caméra R_cam (au centre cx, cy)
        if show_crosshair:
            cls._draw_camera_optical_frame(out, cx, cy)

        # 3. Incrustation des Formes Géométriques
        for s in shapes:
            cls._draw_shape_overlay(out, s)

        # 4. Incrustation des Mires ArUco (Pose 3D & Repère)
        for a in arucos:
            cls._draw_aruco_overlay(out, a)

        # 5. Incrustation de la Main & Inclinaison
        if hand and hand.detected:
            cls._draw_hand_overlay(out, hand, cx, cy)

        # 6. Bannière d'alerte si présente (ex: image noire, attente)
        if warning_msg:
            bw = min(w - 30, 580)
            bh = 36
            bx = (w - bw) // 2
            by = 16
            cls._draw_semi_transparent_rect(out, bx, by, bw, bh, (15, 20, 85), 0.85)
            cv2.rectangle(out, (bx, by), (bx + bw, by + bh), (0, 165, 255), 2)
            cv2.putText(out, warning_msg, (bx + 14, by + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 220, 255), 1, cv2.LINE_AA)

        # 7. Tableau récapitulatif des coordonnées en bas/haut de l'écran
        if show_hud_table:
            cls._draw_hud_telemetry_table(out, shapes, arucos, hand)

        return out

    @classmethod
    def _draw_camera_optical_frame(cls, img: np.ndarray, cx: int, cy: int):
        """Affiche le repère optique R_cam et le réticule au centre image."""
        axis_len = 55
        # Réticule central
        cv2.line(img, (cx - 20, cy), (cx + 20, cy), (0, 255, 200), 1)
        cv2.line(img, (cx, cy - 20), (cx, cy + 20), (0, 255, 200), 1)
        cv2.circle(img, (cx, cy), 12, (0, 255, 200), 1)

        # Axe +X_cam (Rouge, vers la droite)
        cv2.arrowedLine(img, (cx, cy), (cx + axis_len, cy), (40, 50, 240), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.putText(img, "+X_cam", (cx + axis_len + 4, cy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 70, 255), 1)

        # Axe +Y_cam (Vert, vers le bas)
        cv2.arrowedLine(img, (cx, cy), (cx, cy + axis_len), (50, 220, 50), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.putText(img, "+Y_cam", (cx - 52, cy + axis_len + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 230, 60), 1)

        # Axe vertical de référence STOP 0° (-Y_cam, Cyan pointillé vers le haut)
        cls._draw_dashed_line(img, (cx, cy), (cx, cy - 75), (255, 255, 0), 1, 5)
        cv2.putText(img, "REF STOP 0 deg", (cx - 52, cy - 82), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 0), 1)

    @classmethod
    def _draw_shape_overlay(cls, img: np.ndarray, s: ShapeDetectionResult):
        """Trace la boîte orientée, le centroïde, l'angle et le badge de coordonnées de la forme."""
        u, v = s.center_px
        col = s.color_bgr

        # Boîte englobante orientée et contour
        cv2.drawContours(img, [s.box_points], -1, col, 2, cv2.LINE_AA)
        cv2.drawContours(img, [s.contour], -1, (255, 255, 255), 1, cv2.LINE_AA)

        # Centroïde (u, v) avec cible
        cv2.circle(img, (u, v), 5, col, -1, cv2.LINE_AA)
        cv2.circle(img, (u, v), 7, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.line(img, (u - 10, v), (u + 10, v), (255, 255, 255), 1)
        cv2.line(img, (u, v - 10), (u, v + 10), (255, 255, 255), 1)

        # Vecteur d'orientation θ
        theta_rad = math.radians(s.orientation_deg)
        vec_len = 35
        vx = int(round(u + vec_len * math.cos(theta_rad)))
        vy = int(round(v + vec_len * math.sin(theta_rad)))
        cv2.arrowedLine(img, (u, v), (vx, vy), (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.28)

        # Badge d'information de coordonnées au-dessus de la forme (rendu ROI accéléré)
        badge_w, badge_h = 175, 48
        bx = max(10, min(img.shape[1] - badge_w - 10, u - badge_w // 2))
        by = max(10, v - badge_h - 18)

        cls._draw_semi_transparent_rect(img, bx, by, badge_w, badge_h, (16, 20, 26), 0.82)
        cv2.rectangle(img, (bx, by), (bx + badge_w, by + badge_h), col, 1)

        # Ligne 1 : Type + Couleur
        cv2.putText(
            img, f"{s.shape_type} ({s.color_name})", (bx + 6, by + 13),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 240, 255), 1, cv2.LINE_AA
        )
        # Ligne 2 : Coordonnées 2D pixels (u, v) et angle
        cv2.putText(
            img, f"2D:({u},{v})px | Ang:{s.orientation_deg:+.1f}d", (bx + 6, by + 27),
            cv2.FONT_HERSHEY_SIMPLEX, 0.33, (220, 220, 220), 1, cv2.LINE_AA
        )
        # Ligne 3 : Coordonnées 3D métriques (X, Y, Z) en cm
        x_cm, y_cm, z_cm = s.coord_3d_cm
        cv2.putText(
            img, f"3D:[X:{x_cm:+.1f} Y:{y_cm:+.1f} Z:{z_cm:.1f}]cm", (bx + 6, by + 41),
            cv2.FONT_HERSHEY_SIMPLEX, 0.33, (120, 255, 140), 1, cv2.LINE_AA
        )

    @classmethod
    def _draw_aruco_overlay(cls, img: np.ndarray, a: ArucoMarkerResult):
        """Affiche le repère 3D, les coins et les coordonnées de la mire ArUco."""
        u, v = a.center_px
        c_pts = a.corners_px.astype(np.int32)

        # Tracé des 4 coins
        cv2.polylines(img, [c_pts], True, (0, 255, 120), 2, cv2.LINE_AA)
        for idx, (cx, cy) in enumerate(c_pts):
            cv2.circle(img, (cx, cy), 3, (255, 255, 255), -1)
            cv2.putText(img, str(idx), (cx + 4, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 255, 255), 1)

        # Tracé des 3 Axes 3D (X: Rouge, Y: Vert, Z: Bleu)
        ep = a.axis_endpoints_px
        if ep and "origin" in ep:
            orig = ep["origin"]
            cv2.arrowedLine(img, orig, ep["x_axis"], (40, 50, 255), 3, cv2.LINE_AA, tipLength=0.25)
            cv2.putText(img, "+X", ep["x_axis"], cv2.FONT_HERSHEY_SIMPLEX, 0.36, (60, 70, 255), 1)

            cv2.arrowedLine(img, orig, ep["y_axis"], (40, 235, 40), 3, cv2.LINE_AA, tipLength=0.25)
            cv2.putText(img, "+Y", ep["y_axis"], cv2.FONT_HERSHEY_SIMPLEX, 0.36, (50, 240, 50), 1)

            cv2.arrowedLine(img, orig, ep["z_axis"], (255, 140, 20), 3, cv2.LINE_AA, tipLength=0.25)
            cv2.putText(img, "+Z (Normal)", ep["z_axis"], cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 170, 40), 1)

        # Badge ArUco 6D (rendu ROI accéléré)
        badge_w, badge_h = 195, 58
        bx = max(10, min(img.shape[1] - badge_w - 10, u - badge_w // 2))
        by = max(10, v - badge_h - 22)

        cls._draw_semi_transparent_rect(img, bx, by, badge_w, badge_h, (18, 24, 32), 0.84)
        cv2.rectangle(img, (bx, by), (bx + badge_w, by + badge_h), (0, 255, 120), 1)

        # Ligne 1 : ID ArUco & Distance
        cv2.putText(
            img, f"ArUco #{a.marker_id} | Dist: {a.distance_cm:.1f} cm", (bx + 6, by + 14),
            cv2.FONT_HERSHEY_SIMPLEX, 0.39, (0, 255, 120), 1, cv2.LINE_AA
        )
        # Ligne 2 : Coordonnées 3D (X, Y, Z) en cm
        tx, ty, tz = a.tvec_cm
        cv2.putText(
            img, f"3D Cam: [{tx:+.1f}, {ty:+.1f}, {tz:+.1f}] cm", (bx + 6, by + 29),
            cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 220, 255), 1, cv2.LINE_AA
        )
        # Ligne 3 : Angles RPY (Roll, Pitch, Yaw)
        r, p, y_deg = a.rpy_deg
        cv2.putText(
            img, f"RPY: R:{r:+.1f}d P:{p:+.1f}d Y:{y_deg:+.1f}d", (bx + 6, by + 44),
            cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 215, 0), 1, cv2.LINE_AA
        )
        # Ligne 4 : Centroïde 2D
        cv2.putText(
            img, f"Pixel: ({u}, {v}) px", (bx + 6, by + 55),
            cv2.FONT_HERSHEY_SIMPLEX, 0.30, (180, 180, 180), 1, cv2.LINE_AA
        )

    @classmethod
    def _draw_hand_overlay(cls, img: np.ndarray, h: HandTrackingResult, cam_cx: int, cam_cy: int):
        """Affiche le squelette MediaPipe, le repère main et la jauge d'inclinaison STOP 0°."""
        u_p, v_p = h.palm_center_px
        pts = h.landmarks_px

        # 1. Tracé du squelette (21 points)
        for i1, i2 in HAND_CONNECTIONS:
            cv2.line(img, pts[i1], pts[i2], (170, 230, 170), 2, cv2.LINE_AA)
        for idx_pt, pt in enumerate(pts):
            col = (0, 220, 255) if idx_pt in [0, 5, 9, 17, 12] else (255, 255, 255)
            rad = 5 if idx_pt in [0, 9, 12] else 3
            cv2.circle(img, pt, rad, col, -1, cv2.LINE_AA)

        # 2. Centre de la paume
        cv2.circle(img, (u_p, v_p), 6, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, (u_p, v_p), 8, (0, 255, 180), 2, cv2.LINE_AA)

        # 3. Flèche de déviation du centre optique vers la paume
        cv2.arrowedLine(img, (cam_cx, cam_cy), (u_p, v_p), (255, 0, 240), 2, cv2.LINE_AA, tipLength=0.12)

        # 4. Axe de référence STOP 0° au-dessus de la paume
        axis_len = 78
        cls._draw_dashed_line(img, (u_p, v_p), (u_p, v_p - axis_len), (255, 255, 0), 2, 6)
        cv2.putText(img, "0 deg (STOP)", (u_p - 40, v_p - axis_len - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 0), 1)

        # 5. Secteur angulaire de roulis (arc)
        arc_radius = 45
        start_angle = -90.0
        end_angle = -90.0 + h.roll_deg
        arc_color = (0, 255, 128) if abs(h.roll_deg) < 6.0 else (0, 215, 255)
        cv2.ellipse(
            img, (u_p, v_p), (arc_radius, arc_radius),
            0.0, min(start_angle, end_angle), max(start_angle, end_angle),
            arc_color, 3, cv2.LINE_AA
        )

        # 6. Axe directeur de la main (+Y_hand)
        roll_rad = math.radians(h.roll_deg)
        dir_x = int(round(u_p + axis_len * math.sin(roll_rad)))
        dir_y = int(round(v_p - axis_len * math.cos(roll_rad)))
        cv2.arrowedLine(img, (u_p, v_p), (dir_x, dir_y), (0, 255, 180), 3, cv2.LINE_AA, tipLength=0.22)
        cv2.putText(img, f"+Y_hand ({h.roll_deg:+.1f} deg)", (dir_x + 5, dir_y), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 180), 1)

        # 7. Badge de Suivi de Main (rendu ROI accéléré)
        badge_w, badge_h = 190, 52
        bx = max(10, min(img.shape[1] - badge_w - 10, u_p + 25))
        by = max(10, min(img.shape[0] - badge_h - 10, v_p - 25))

        cls._draw_semi_transparent_rect(img, bx, by, badge_w, badge_h, (18, 24, 32), 0.84)
        cv2.rectangle(img, (bx, by), (bx + badge_w, by + badge_h), (0, 255, 180), 1)

        cv2.putText(img, f"[HAND] {h.gesture} ({h.handedness})", (bx + 6, by + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 180), 1)
        cv2.putText(img, f"Roll: {h.roll_deg:+.1f}d | STOP: 0d", (bx + 6, by + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 230, 50), 1)
        px_cm, py_cm, pz_cm = h.palm_3d_cm
        cv2.putText(img, f"3D:[X:{px_cm:+.1f} Y:{py_cm:+.1f} Z:{pz_cm:.1f}]cm", (bx + 6, by + 42), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 220, 255), 1)

    @classmethod
    def _draw_hud_telemetry_table(
        cls,
        img: np.ndarray,
        shapes: List[ShapeDetectionResult],
        arucos: List[ArucoMarkerResult],
        hand: Optional[HandTrackingResult]
    ):
        """Bandeau HUD semi-transparent multi-lignes structuré, adapté à toute résolution."""
        h, w = img.shape[:2]
        hud_h = 68
        hud_y1 = max(0, h - hud_h)

        cls._draw_semi_transparent_rect(img, 0, hud_y1, w, hud_h, (12, 16, 22), 0.88)
        cv2.line(img, (0, hud_y1), (w, hud_y1), (0, 229, 255), 1)

        # Ligne 1 : Titre HUD & Nombre d'objets
        hand_detected_str = f"Hand: {hand.gesture} ({hand.handedness})" if hand and hand.detected else "Hand: None"
        title_str = "2D/3D COORDINATE ESTIMATION (R_cam Frame)"
        count_str = f"Shapes: {len(shapes)} | ArUco: {len(arucos)} | {hand_detected_str}"
        cv2.putText(img, title_str, (12, hud_y1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 229, 255), 1, cv2.LINE_AA)
        (tw_title, _), _ = cv2.getTextSize(title_str, cv2.FONT_HERSHEY_SIMPLEX, 0.35, 1)
        (tw_cnt, _), _ = cv2.getTextSize(count_str, cv2.FONT_HERSHEY_SIMPLEX, 0.33, 1)
        if w - tw_cnt - 12 > (tw_title + 24):
            cv2.putText(img, count_str, (w - tw_cnt - 12, hud_y1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (0, 255, 180), 1, cv2.LINE_AA)

        # Ligne 2 : Télémétrie ArUco
        if arucos:
            a = arucos[0]
            tx, ty, tz = a.tvec_cm
            r, p, y = a.rpy_deg
            l2 = f"[ArUco #{a.marker_id}] 2D:({a.center_px[0]},{a.center_px[1]}) | 3D:[X:{tx:+.1f} Y:{ty:+.1f} Z:{tz:.1f}]cm | Dist:{a.distance_cm:.1f}cm | RPY:({r:+.0f},{p:+.0f},{y:+.0f})d"
            if len(arucos) > 1:
                l2 += f" (+{len(arucos)-1})"
            cv2.putText(img, l2, (12, hud_y1 + 34), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (0, 255, 120), 1, cv2.LINE_AA)
        else:
            cv2.putText(img, "[ArUco] No marker in field of view (awaiting marker #582)", (12, hud_y1 + 34), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (140, 150, 160), 1, cv2.LINE_AA)

        # Ligne 3 : Télémétrie Formes et/ou Main
        l3_parts = []
        if shapes:
            s = shapes[0]
            sx, sy, sz = s.coord_3d_cm
            w_mm, h_mm = s.dims_mm
            l3_parts.append(f"[{s.shape_type} {s.color_name}] 2D:({s.center_px[0]},{s.center_px[1]}) | 3D:[{sx:+.1f},{sy:+.1f},{sz:.1f}]cm | Ang:{s.orientation_deg:+.0f}d | Dim:{w_mm:.0f}x{h_mm:.0f}mm")
            if len(shapes) > 1:
                l3_parts[0] += f" (+{len(shapes)-1})"
        if hand and hand.detected:
            hx, hy, hz = hand.palm_3d_cm
            l3_parts.append(f"[Hand: {hand.gesture} ({hand.handedness})] 2D:({hand.palm_center_px[0]},{hand.palm_center_px[1]}) | Roll:{hand.roll_deg:+.1f}d (STOP 0d)")

        if l3_parts:
            l3_text = "  |  ".join(l3_parts)
            # Tronquer proprement si dépasse la largeur écran
            (tw3, _), _ = cv2.getTextSize(l3_text, cv2.FONT_HERSHEY_SIMPLEX, 0.33, 1)
            if tw3 > (w - 24):
                l3_text = l3_parts[0]
            cv2.putText(img, l3_text, (12, hud_y1 + 52), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (220, 225, 230), 1, cv2.LINE_AA)
        else:
            cv2.putText(img, "Waiting for objects or shapes on workspace...", (12, hud_y1 + 52), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (140, 150, 160), 1, cv2.LINE_AA)

    @staticmethod
    def _draw_dashed_line(img: np.ndarray, pt1: Tuple[int, int], pt2: Tuple[int, int], color: Tuple[int, int, int], thickness: int = 1, gap: int = 5):
        """Dessine une ligne pointillée élégante."""
        dist = math.hypot(pt2[0] - pt1[0], pt2[1] - pt1[1])
        if dist < 1e-4:
            return
        pts_count = int(dist / gap)
        for i in range(0, pts_count, 2):
            r1 = i / pts_count
            r2 = min(1.0, (i + 1) / pts_count)
            p1 = (int(round(pt1[0] + (pt2[0] - pt1[0]) * r1)), int(round(pt1[1] + (pt2[1] - pt1[1]) * r1)))
            p2 = (int(round(pt1[0] + (pt2[0] - pt1[0]) * r2)), int(round(pt1[1] + (pt2[1] - pt1[1]) * r2)))
            cv2.line(img, p1, p2, color, thickness, cv2.LINE_AA)


# ==============================================================================
# 6. Orchestrateur Central : VisionEngine
# ==============================================================================
class VisionEngine:
    """
    Unified orchestrator integrating all computer vision modules:
    - 2D geometric shape detection
    - 3D ArUco calibration (solvePnP)
    - MediaPipe hand tracking & STOP 0° roll angle estimation
    - High-performance HUD overlays & coordinate telemetry
    """

    def __init__(
        self,
        marker_size_m: float = 0.100,
        aruco_dict_id: int = cv2.aruco.DICT_5X5_1000,
        enable_shapes: bool = False,
        enable_aruco: bool = False,
        enable_hand: bool = True,
        table_z_m: float = 0.450,
        mirror_mode: bool = False,
        flip_handedness: Optional[bool] = None
    ):
        self.intrinsics = CameraIntrinsics.default_realsense_d435(640, 480)
        self.shape_detector = GeometricShapeDetector(min_area=350.0)
        self.aruco_detector = ArucoCalibrationDetector(dict_id=aruco_dict_id, marker_size_m=marker_size_m)
        self.hand_detector = HandTrackingDetector()
        self.synthetic_scene = SyntheticVisionScene(aruco_dict_id=aruco_dict_id)

        self.enable_shapes = enable_shapes
        self.enable_aruco = enable_aruco
        self.enable_hand = enable_hand
        self.table_z_m = table_z_m
        self.mirror_mode = mirror_mode
        self.flip_handedness = flip_handedness

        self.show_grid = False
        self.show_crosshair = True
        self.show_hud_table = False

    def process_frame(
        self,
        frame_bgr: np.ndarray,
        synthetic_landmarks: Optional[List[Tuple[float, float, float]]] = None,
        cam_pose_base: Optional[Tuple[np.ndarray, np.ndarray]] = None,
        table_z_base_m: float = 0.0,
    ) -> VisionFrameResult:
        """Executes the full perception pipeline on the frame."""
        working_frame = frame_bgr
        is_mirrored = False
        if self.mirror_mode and synthetic_landmarks is None:
            working_frame = cv2.flip(frame_bgr, 1)
            is_mirrored = True

        h, w = working_frame.shape[:2]
        if w != self.intrinsics.width or h != self.intrinsics.height:
            self.intrinsics.scale_to_resolution(w, h)

        # Check for dark / black frame
        warning_msg: Optional[str] = None
        mean_intensity = float(np.mean(working_frame))
        if mean_intensity < 3.5 and synthetic_landmarks is None:
            warning_msg = "⚠️ DARK/BLACK FRAME (SOMBRE/NOIRE - Mean < 3.5): Check camera lens cap or USB connection"

        # 1. ArUco detection
        arucos: List[ArucoMarkerResult] = []
        if self.enable_aruco and mean_intensity >= 3.5:
            try:
                detect_frame = frame_bgr if is_mirrored else working_frame
                arucos = self.aruco_detector.detect(detect_frame, self.intrinsics)
                if is_mirrored and arucos:
                    for a in arucos:
                        a.corners_px[:, 0] = float(w - 1) - a.corners_px[:, 0]
                        a.center_px = (int((w - 1) - a.center_px[0]), a.center_px[1])
                        for k, (ep_x, ep_y) in list(a.axis_endpoints_px.items()):
                            a.axis_endpoints_px[k] = (int((w - 1) - ep_x), ep_y)
            except Exception:
                arucos = []

        working_z = self.table_z_m
        if arucos and 0.15 <= float(arucos[0].tvec_m[2]) <= 2.50:
            working_z = float(arucos[0].tvec_m[2])

        # 2. Geometric Shape detection
        shapes: List[ShapeDetectionResult] = []
        if self.enable_shapes and mean_intensity >= 3.5:
            try:
                exclude_polys = [a.corners_px for a in arucos] if arucos else None
                shapes = self.shape_detector.detect(
                    working_frame,
                    self.intrinsics,
                    table_z_m=working_z,
                    exclude_polys=exclude_polys,
                    cam_pose_base=cam_pose_base,
                    table_z_base_m=table_z_base_m,
                )
            except Exception:
                shapes = []

        # 3. Hand tracking & tilt detection
        hand_result: Optional[HandTrackingResult] = None
        if self.enable_hand:
            try:
                hand_result = self.hand_detector.detect(
                    working_frame,
                    self.intrinsics,
                    synthetic_landmarks,
                    is_mirrored=is_mirrored,
                    flip_handedness=self.flip_handedness
                )
            except Exception:
                hand_result = None

        # 4. Augmented overlay rendering
        annotated = VisionOverlayRenderer.render_overlay(
            frame_bgr=working_frame,
            shapes=shapes,
            arucos=arucos,
            hand=hand_result,
            intrinsics=self.intrinsics,
            show_grid=self.show_grid,
            show_crosshair=self.show_crosshair,
            show_hud_table=self.show_hud_table,
            warning_msg=warning_msg
        )

        return VisionFrameResult(
            frame_bgr=working_frame,
            annotated_bgr=annotated,
            shapes=shapes,
            arucos=arucos,
            hand=hand_result,
            timestamp=time.time(),
            intrinsics=self.intrinsics,
            warning_msg=warning_msg
        )

    def generate_standby_frame(
        self, width: int = 640, height: int = 480, status_text: str = "Waiting for video stream...", source_name: str = ""
    ) -> np.ndarray:
        """Generates a clean standby image without injecting synthetic objects or hands."""
        img = np.zeros((height, width, 3), dtype=np.uint8)
        img[:] = (22, 26, 32)
        cv2.rectangle(img, (15, 15), (width - 15, height - 15), (45, 55, 70), 1)

        t_title = "STANDBY - CAMERA STREAM"
        cv2.putText(img, t_title, (width // 2 - 130, height // 2 - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 229, 255), 2, cv2.LINE_AA)
        cv2.putText(img, status_text, (width // 2 - 165, height // 2 + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 200, 215), 1, cv2.LINE_AA)
        if source_name:
            cv2.putText(img, f"Source: {source_name}", (width // 2 - 120, height // 2 + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (130, 150, 175), 1, cv2.LINE_AA)
        cv2.putText(img, "No false detection injected - Connect or start camera", (width // 2 - 215, height // 2 + 65), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (100, 115, 135), 1, cv2.LINE_AA)
        return img

    def set_aruco_dictionary(self, dict_id: int):
        """Met à jour le dictionnaire ArUco actif."""
        self.aruco_detector.set_dictionary(dict_id)
        self.synthetic_scene = SyntheticVisionScene(aruco_dict_id=dict_id)

    def generate_synthetic_frame(self, width: int = 640, height: int = 480) -> Tuple[np.ndarray, List[Tuple[float, float, float]]]:
        """Génère la mire virtuelle animée."""
        return self.synthetic_scene.generate_frame(width, height)

