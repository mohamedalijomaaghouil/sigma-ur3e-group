#!/usr/bin/env python3
"""
calibrate_camera_intrinsics.py — Calibration Intrinsèque & Validation Usine (Step 1)
====================================================================================
Calibre les paramètres intrinsèques (K, D) de la caméra Intel RealSense D435
à partir d'une série d'images d'échiquier (`cv2.calibrateCamera`) ou ChArUco
(`cv2.aruco.calibrateCameraCharuco`), et valide le résultat contre les paramètres
d'usine lus sur l'EEPROM / `/camera/camera/color/camera_info`.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, asdict
import glob
import json
import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    from perception.ur3e_vision_pipeline import create_aruco_detector_parameters
except ImportError:
    import os
    import sys
    _PERC_PKG = os.path.abspath(
        os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "perception")
    )
    if _PERC_PKG not in sys.path:
        sys.path.insert(0, _PERC_PKG)
    from perception.ur3e_vision_pipeline import create_aruco_detector_parameters

# Intrinsèques d'usine observées sur la RealSense D435 de la cellule (640x480)
FACTORY_D435_DEFAULTS: Dict[str, float] = {
    "fx": 603.8376,
    "fy": 603.9025,
    "cx": 333.5680,
    "cy": 240.0000,
    "width": 640,
    "height": 480,
}


@dataclass
class IntrinsicCalibrationReport:
    num_images_total: int
    num_images_used: int
    image_size: Tuple[int, int]
    fx: float
    fy: float
    cx: float
    cy: float
    dist_coeffs: List[float]
    rmse_reprojection_px: float
    max_reprojection_px: float
    per_view_errors_px: List[float]
    factory_comparison: Dict[str, float]


def calibrate_chessboard_images(
    images: List[np.ndarray],
    pattern_size: Tuple[int, int] = (9, 6),
    square_size_m: float = 0.024,
    factory_ref: Optional[Dict[str, float]] = None,
) -> IntrinsicCalibrationReport:
    """Calibre K et D à partir d'une liste d'images BGR contenant un échiquier."""
    if not images:
        raise ValueError("Aucune image fournie pour la calibration intrinsèque.")

    cols, rows = int(pattern_size[0]), int(pattern_size[1])
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size_m)

    objpoints: List[np.ndarray] = []
    imgpoints: List[np.ndarray] = []
    img_shape: Optional[Tuple[int, int]] = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for img in images:
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        img_shape = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(
            gray, (cols, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if not found:
            continue
        corners_sub = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners_sub)

    if len(objpoints) < 3 or img_shape is None:
        raise RuntimeError(f"Mire détectée sur seulement {len(objpoints)}/{len(images)} images (min 3 requis).")

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, img_shape, None, None)

    per_view: List[float] = []
    for i in range(len(objpoints)):
        proj, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, dist)
        err = float(np.sqrt(np.mean(np.sum((imgpoints[i] - proj) ** 2, axis=2))))
        per_view.append(round(err, 4))

    ref = factory_ref or FACTORY_D435_DEFAULTS
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    comparison = {
        "factory_fx": float(ref["fx"]),
        "factory_fy": float(ref["fy"]),
        "factory_cx": float(ref["cx"]),
        "factory_cy": float(ref["cy"]),
        "delta_fx_px": round(fx - float(ref["fx"]), 3),
        "delta_fy_px": round(fy - float(ref["fy"]), 3),
        "delta_cx_px": round(cx - float(ref["cx"]), 3),
        "delta_cy_px": round(cy - float(ref["cy"]), 3),
        "rel_fx_pct": round(100.0 * (fx - float(ref["fx"])) / max(1.0, float(ref["fx"])), 3),
        "rel_fy_pct": round(100.0 * (fy - float(ref["fy"])) / max(1.0, float(ref["fy"])), 3),
        "metric_noise_at_350mm_mm": round(float(rms) * 0.350 / max(1.0, fx) * 1000.0, 3),
    }

    return IntrinsicCalibrationReport(
        num_images_total=len(images),
        num_images_used=len(objpoints),
        image_size=img_shape,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        dist_coeffs=[float(v) for v in dist.ravel()[:5]],
        rmse_reprojection_px=float(rms),
        max_reprojection_px=float(max(per_view)) if per_view else float(rms),
        per_view_errors_px=per_view,
        factory_comparison=comparison,
    )


def generate_synthetic_chessboard_dataset(
    num_views: int = 12,
    pattern_size: Tuple[int, int] = (7, 5),
    square_size_m: float = 0.025,
    K_true: Optional[np.ndarray] = None,
    width: int = 640,
    height: int = 480,
) -> List[np.ndarray]:
    """Génère un jeu d'images synthétiques d'échiquier sous différents angles pour auto-test."""
    if K_true is None:
        K_true = np.array([
            [FACTORY_D435_DEFAULTS["fx"], 0.0, FACTORY_D435_DEFAULTS["cx"]],
            [0.0, FACTORY_D435_DEFAULTS["fy"], FACTORY_D435_DEFAULTS["cy"]],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

    cols, rows = pattern_size
    sq_px = 42
    board_w = (cols + 2) * sq_px
    board_h = (rows + 2) * sq_px
    board = np.full((board_h, board_w), 245, dtype=np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                x0, y0 = (c + 1) * sq_px - sq_px // 2, (r + 1) * sq_px - sq_px // 2
                board[y0:y0 + sq_px, x0:x0 + sq_px] = 20

    # Coins 3D du plateau canonique
    bw_m = board_w / sq_px * square_size_m
    bh_m = board_h / sq_px * square_size_m
    src_pts = np.array([[0, 0], [board_w, 0], [board_w, board_h], [0, board_h]], dtype=np.float32)
    obj_corners = np.array([
        [-bw_m / 2, -bh_m / 2, 0.0],
        [ bw_m / 2, -bh_m / 2, 0.0],
        [ bw_m / 2,  bh_m / 2, 0.0],
        [-bw_m / 2,  bh_m / 2, 0.0],
    ], dtype=np.float32)

    images: List[np.ndarray] = []
    for k in range(num_views):
        ang = 2.0 * math.pi * k / max(1, num_views)
        rvec = np.array([
            0.35 * math.sin(ang),
            0.35 * math.cos(ang),
            0.20 * math.sin(2.0 * ang),
        ], dtype=np.float64)
        tvec = np.array([
            0.04 * math.cos(ang),
            0.03 * math.sin(ang),
            0.40 + 0.06 * (k % 3),
        ], dtype=np.float64)
        proj, _ = cv2.projectPoints(obj_corners, rvec, tvec, K_true, np.zeros(5))
        dst_pts = proj.reshape(4, 2).astype(np.float32)
        H = cv2.getPerspectiveTransform(src_pts, dst_pts)
        warped = cv2.warpPerspective(board, H, (width, height), borderValue=180)
        images.append(cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR))
    return images


def calibrate_charuco_images(
    images: List[np.ndarray],
    squares_x: int = 7,
    squares_y: int = 5,
    square_size_m: float = 0.030,
    marker_size_m: float = 0.022,
    dict_id: int = cv2.aruco.DICT_5X5_1000,
    factory_ref: Optional[Dict[str, float]] = None,
) -> IntrinsicCalibrationReport:
    """Calibre K et D à partir d'images ChArUco (compatible OpenCV 4.6 et 4.7+)."""
    if not images:
        raise ValueError("Aucune image fournie pour la calibration ChArUco.")

    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        board = cv2.aruco.CharucoBoard_create(
            int(squares_x), int(squares_y), float(square_size_m), float(marker_size_m), aruco_dict
        )
    else:
        board = cv2.aruco.CharucoBoard(
            (int(squares_x), int(squares_y)), float(square_size_m), float(marker_size_m), aruco_dict
        )

    aruco_params = create_aruco_detector_parameters()
    detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

    all_charuco_corners: List[np.ndarray] = []
    all_charuco_ids: List[np.ndarray] = []
    img_shape: Optional[Tuple[int, int]] = None

    for img in images:
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        img_shape = (gray.shape[1], gray.shape[0])
        corners, ids, _ = detector.detectMarkers(gray)
        if ids is None or len(ids) < 3:
            continue
        ret_n, c_corners, c_ids = cv2.aruco.interpolateCornersCharuco(corners, ids, gray, board)
        if ret_n is not None and ret_n >= 6 and c_corners is not None and c_ids is not None:
            all_charuco_corners.append(c_corners)
            all_charuco_ids.append(c_ids)

    if len(all_charuco_corners) < 3 or img_shape is None:
        raise RuntimeError(f"Mire ChArUco détectée sur seulement {len(all_charuco_corners)}/{len(images)} images.")

    rms, K, dist, rvecs, tvecs = cv2.aruco.calibrateCameraCharuco(
        all_charuco_corners, all_charuco_ids, board, img_shape, None, None
    )

    chess_obj_pts = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
    per_view: List[float] = []
    for i in range(len(all_charuco_corners)):
        obj_i = chess_obj_pts[all_charuco_ids[i].ravel()]
        proj, _ = cv2.projectPoints(obj_i, rvecs[i], tvecs[i], K, dist)
        err = float(np.sqrt(np.mean(np.sum((all_charuco_corners[i] - proj) ** 2, axis=2))))
        per_view.append(round(err, 4))

    ref = factory_ref or FACTORY_D435_DEFAULTS
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    comparison = {
        "factory_fx": float(ref["fx"]),
        "factory_fy": float(ref["fy"]),
        "factory_cx": float(ref["cx"]),
        "factory_cy": float(ref["cy"]),
        "delta_fx_px": round(fx - float(ref["fx"]), 3),
        "delta_fy_px": round(fy - float(ref["fy"]), 3),
        "delta_cx_px": round(cx - float(ref["cx"]), 3),
        "delta_cy_px": round(cy - float(ref["cy"]), 3),
        "rel_fx_pct": round(100.0 * (fx - float(ref["fx"])) / max(1.0, float(ref["fx"])), 3),
        "rel_fy_pct": round(100.0 * (fy - float(ref["fy"])) / max(1.0, float(ref["fy"])), 3),
        "metric_noise_at_350mm_mm": round(float(rms) * 0.350 / max(1.0, fx) * 1000.0, 3),
    }
    return IntrinsicCalibrationReport(
        num_images_total=len(images),
        num_images_used=len(all_charuco_corners),
        image_size=img_shape,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        dist_coeffs=[float(v) for v in dist.ravel()[:5]],
        rmse_reprojection_px=float(rms),
        max_reprojection_px=float(max(per_view)) if per_view else float(rms),
        per_view_errors_px=per_view,
        factory_comparison=comparison,
    )


def main():
    parser = argparse.ArgumentParser(description="Calibration intrinsèque caméra RealSense D435 (Step 1)")
    parser.add_argument("--images-glob", type=str, default="", help="Motif glob vers les images d'échiquier/ChArUco")
    parser.add_argument("--charuco", action="store_true", help="Utiliser la calibration ChArUco au lieu du damier")
    parser.add_argument("--cols", type=int, default=9, help="Coins internes (damier) ou carrés X (ChArUco)")
    parser.add_argument("--rows", type=int, default=6, help="Coins internes (damier) ou carrés Y (ChArUco)")
    parser.add_argument("--square-mm", type=float, default=24.0, help="Taille d'une case en mm (défaut: 24.0)")
    parser.add_argument("--marker-mm", type=float, default=18.0, help="Taille d'un marqueur ChArUco en mm (défaut: 18.0)")
    parser.add_argument("--out-json", type=str, default="", help="Fichier JSON de sortie")
    parser.add_argument("--self-test", action="store_true", help="Exécute une calibration de validation sur mire synthétique")
    args = parser.parse_args()

    if args.self_test or not args.images_glob:
        imgs = generate_synthetic_chessboard_dataset(num_views=10, pattern_size=(7, 5), square_size_m=0.025)
        rep = calibrate_chessboard_images(imgs, pattern_size=(7, 5), square_size_m=0.025)
    else:
        paths = sorted(glob.glob(args.images_glob))
        imgs = [cv2.imread(p) for p in paths]
        if args.charuco:
            rep = calibrate_charuco_images(
                imgs, squares_x=args.cols, squares_y=args.rows,
                square_size_m=args.square_mm / 1000.0, marker_size_m=args.marker_mm / 1000.0,
            )
        else:
            rep = calibrate_chessboard_images(imgs, pattern_size=(args.cols, args.rows), square_size_m=args.square_mm / 1000.0)

    out = asdict(rep)
    print(json.dumps(out, indent=2))
    if args.out_json:
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)


if __name__ == "__main__":
    main()
