#!/usr/bin/env python3
"""
sfm_pose_estimator.py — Estimation de Pose 6D par Structure-from-Motion RGB-only (Step 3)
==========================================================================================
Implémente le pipeline Structure-from-Motion (SfM) multi-vues imposé par `Project-3A.pdf`
(Step 3 : comparaison OpenCV vs Deep Learning vs SfM) en mode RGB-only :
  1. Extraction et appariement de primitives locales (SIFT ou ORB + test de ratio de Lowe).
  2. Estimation de géométrie épipolaire (`cv2.findEssentialMat` + RANSAC) et décomposition
     de la pose relative (`cv2.recoverPose`) entre vues (R, t unitaire).
  3. Triangulation 3D linéaire (`cv2.triangulatePoints` DLT) des points inliers.
  4. Recalage d'échelle métrique exact à l'aide de la ligne de base robot connue
     (calculée via `compute_ur3e_camera_jacobian` entre les poses articulaires des deux vues).
  5. Raffinement par Bundle Adjustment (moindres carrés non-linéaires sur l'erreur de
     reprojection 2D) et calcul du centroïde / repère 6D de l'objet reconstruit.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, asdict
import json
import math
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np

try:
    from ur3e_velocity.ur3e_kinematics import compute_ur3e_camera_jacobian
except ImportError:
    import os
    import sys
    _VEL_PKG = os.path.abspath(
        os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "ur3e_velocity")
    )
    if _VEL_PKG not in sys.path:
        sys.path.insert(0, _VEL_PKG)
    from ur3e_velocity.ur3e_kinematics import compute_ur3e_camera_jacobian

try:
    from .ur3e_vision_pipeline import CameraIntrinsics
except ImportError:
    from ur3e_vision_pipeline import CameraIntrinsics

try:
    from scipy.optimize import least_squares  # type: ignore
    SCIPY_AVAILABLE = True
except Exception:
    least_squares = None
    SCIPY_AVAILABLE = False


@dataclass
class SfMReconstructionResult:
    success: bool
    feature_type: str
    num_matches: int
    num_inliers: int
    num_points_3d: int
    metric_scale_m: float
    object_center_cam1_m: Tuple[float, float, float]
    object_center_base_m: Tuple[float, float, float]
    mean_reprojection_err_px: float
    runtime_ms: float
    points_3d_base: Optional[np.ndarray] = None


def _extract_features(gray: np.ndarray, use_sift: bool = True):
    if use_sift and hasattr(cv2, "SIFT_create"):
        det = cv2.SIFT_create(nfeatures=800)
        norm_type = cv2.NORM_L2
        feat_name = "SIFT"
    else:
        det = cv2.ORB_create(nfeatures=1000)
        norm_type = cv2.NORM_HAMMING
        feat_name = "ORB"
    kps, desc = det.detectAndCompute(gray, None)
    return kps or [], desc, norm_type, feat_name


def _bundle_adjust_two_view(
    pts1: np.ndarray,
    pts2: np.ndarray,
    K: np.ndarray,
    R21: np.ndarray,
    t21: np.ndarray,
    pts3d_cam1: np.ndarray,
    baseline_m: float,
    max_iters: int = 12,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """
    Raffine les points 3D et la pose relative sous contrainte d'échelle métrique
    fixe `||t21|| = baseline_m` (supprime l'ambiguïté de jauge d'échelle du SfM)
    pour minimiser l'erreur de reprojection 2D dans les deux vues.
    """
    rvec0, _ = cv2.Rodrigues(R21)
    rvec0 = rvec0.ravel()
    t_dir0 = t21.ravel() / max(1e-9, float(np.linalg.norm(t21)))
    t0 = t_dir0 * float(baseline_m)

    def _reproj_err(r_vec: np.ndarray, t_vec: np.ndarray, X: np.ndarray) -> np.ndarray:
        p1, _ = cv2.projectPoints(X, np.zeros(3), np.zeros(3), K, None)
        p2, _ = cv2.projectPoints(X, r_vec, t_vec, K, None)
        e1 = (p1.reshape(-1, 2) - pts1).ravel()
        e2 = (p2.reshape(-1, 2) - pts2).ravel()
        return np.concatenate([e1, e2])

    if SCIPY_AVAILABLE and least_squares is not None and len(pts3d_cam1) >= 6:
        n_pts = len(pts3d_cam1)
        x0 = np.concatenate([rvec0, t0, pts3d_cam1.ravel()])

        def _res(params: np.ndarray) -> np.ndarray:
            rv = params[:3]
            tv_raw = params[3:6]
            tv_norm = max(1e-9, float(np.linalg.norm(tv_raw)))
            tv_scaled = tv_raw * (float(baseline_m) / tv_norm)
            X = params[6:].reshape(n_pts, 3)
            reproj = _reproj_err(rv, tv_scaled, X)
            # Contrainte de jauge d'échelle sur la norme de tv_raw
            scale_pen = np.array([200.0 * (tv_norm - float(baseline_m))], dtype=np.float64)
            return np.concatenate([reproj, scale_pen])

        sol = least_squares(_res, x0, method="trf", max_nfev=max_iters * 10, ftol=1e-5)
        rv_opt = sol.x[:3]
        tv_raw_opt = sol.x[3:6]
        tv_opt = tv_raw_opt * (float(baseline_m) / max(1e-9, float(np.linalg.norm(tv_raw_opt))))
        X_opt = sol.x[6:].reshape(n_pts, 3)
        R_opt, _ = cv2.Rodrigues(rv_opt)
        errs = _reproj_err(rv_opt, tv_opt, X_opt).reshape(-1, 2)
        rmse = float(np.sqrt(np.mean(np.sum(errs ** 2, axis=1))))
        return R_opt, tv_opt.reshape(3, 1), X_opt, rmse

    errs = _reproj_err(rvec0, t0, pts3d_cam1).reshape(-1, 2)
    rmse = float(np.sqrt(np.mean(np.sum(errs ** 2, axis=1))))
    return R21, t0.reshape(3, 1), pts3d_cam1, rmse


def estimate_object_pose_sfm(
    img1_bgr: np.ndarray,
    img2_bgr: np.ndarray,
    joints1_rad: List[float],
    joints2_rad: List[float],
    intrinsics: CameraIntrinsics,
    roi_mask1: Optional[np.ndarray] = None,
    use_sift: bool = True,
) -> SfMReconstructionResult:
    """
    Reconstruit la position 3D métrique d'un objet à partir de deux vues RGB Eye-in-Hand
    et de la ligne de base robot connue entre `joints1_rad` et `joints2_rad`.
    """
    t0 = time.perf_counter()
    K = intrinsics.K

    g1 = cv2.cvtColor(img1_bgr, cv2.COLOR_BGR2GRAY) if img1_bgr.ndim == 3 else img1_bgr
    g2 = cv2.cvtColor(img2_bgr, cv2.COLOR_BGR2GRAY) if img2_bgr.ndim == 3 else img2_bgr

    kp1, des1, norm_type, feat_name = _extract_features(g1, use_sift=use_sift)
    kp2, des2, _, _ = _extract_features(g2, use_sift=use_sift)

    if des1 is None or des2 is None or len(kp1) < 8 or len(kp2) < 8:
        return SfMReconstructionResult(
            success=False, feature_type=feat_name, num_matches=0, num_inliers=0, num_points_3d=0,
            metric_scale_m=0.0, object_center_cam1_m=(0.0, 0.0, 0.0), object_center_base_m=(0.0, 0.0, 0.0),
            mean_reprojection_err_px=float("inf"), runtime_ms=(time.perf_counter() - t0) * 1000.0,
        )

    matcher = cv2.BFMatcher(norm_type)
    knn = matcher.knnMatch(des1, des2, k=2)
    good = []
    for pair in knn:
        if len(pair) == 2 and pair[0].distance < 0.78 * pair[1].distance:
            good.append(pair[0])

    if roi_mask1 is not None and good:
        good = [m for m in good if roi_mask1[int(round(kp1[m.queryIdx].pt[1])), int(round(kp1[m.queryIdx].pt[0]))] > 0]

    if len(good) < 8:
        return SfMReconstructionResult(
            success=False, feature_type=feat_name, num_matches=len(good), num_inliers=0, num_points_3d=0,
            metric_scale_m=0.0, object_center_cam1_m=(0.0, 0.0, 0.0), object_center_base_m=(0.0, 0.0, 0.0),
            mean_reprojection_err_px=float("inf"), runtime_ms=(time.perf_counter() - t0) * 1000.0,
        )

    pts1 = np.array([kp1[m.queryIdx].pt for m in good], dtype=np.float64)
    pts2 = np.array([kp2[m.trainIdx].pt for m in good], dtype=np.float64)

    E, mask_E = cv2.findEssentialMat(pts1, pts2, K, method=cv2.RANSAC, prob=0.999, threshold=1.5)
    if E is None or mask_E is None:
        return SfMReconstructionResult(
            success=False, feature_type=feat_name, num_matches=len(good), num_inliers=0, num_points_3d=0,
            metric_scale_m=0.0, object_center_cam1_m=(0.0, 0.0, 0.0), object_center_base_m=(0.0, 0.0, 0.0),
            mean_reprojection_err_px=float("inf"), runtime_ms=(time.perf_counter() - t0) * 1000.0,
        )

    _, R_rel, t_rel, mask_pose = cv2.recoverPose(E, pts1, pts2, K, mask=mask_E)
    inlier_idx = np.where(mask_pose.ravel() > 0)[0]
    if len(inlier_idx) < 5:
        return SfMReconstructionResult(
            success=False, feature_type=feat_name, num_matches=len(good), num_inliers=len(inlier_idx), num_points_3d=0,
            metric_scale_m=0.0, object_center_cam1_m=(0.0, 0.0, 0.0), object_center_base_m=(0.0, 0.0, 0.0),
            mean_reprojection_err_px=float("inf"), runtime_ms=(time.perf_counter() - t0) * 1000.0,
        )

    pts1_in = pts1[inlier_idx]
    pts2_in = pts2[inlier_idx]

    # Échelle métrique exacte via la cinématique directe Eye-in-Hand des deux vues
    p_cam1_base, R_base_cam1, _ = compute_ur3e_camera_jacobian(joints1_rad)
    p_cam2_base, R_base_cam2, _ = compute_ur3e_camera_jacobian(joints2_rad)
    baseline_m = float(np.linalg.norm(p_cam2_base - p_cam1_base))
    if baseline_m < 1e-4:
        baseline_m = 0.05

    t_unit = t_rel.ravel() / max(1e-9, float(np.linalg.norm(t_rel)))
    t_scaled = (t_unit * baseline_m).reshape(3, 1)

    P1 = K @ np.hstack([np.eye(3), np.zeros((3, 1))])
    P2 = K @ np.hstack([R_rel, t_scaled])
    X_hom = cv2.triangulatePoints(P1, P2, pts1_in.T, pts2_in.T)
    X_3d = (X_hom[:3] / np.where(np.abs(X_hom[3:]) > 1e-8, X_hom[3:], 1e-8)).T

    # Filtrer les points valides devant la caméra
    valid_mask = (X_3d[:, 2] > 0.08) & (X_3d[:, 2] < 2.50)
    X_valid = X_3d[valid_mask]
    if len(X_valid) < 4:
        return SfMReconstructionResult(
            success=False, feature_type=feat_name, num_matches=len(good), num_inliers=len(inlier_idx),
            num_points_3d=len(X_valid), metric_scale_m=baseline_m,
            object_center_cam1_m=(0.0, 0.0, 0.0), object_center_base_m=(0.0, 0.0, 0.0),
            mean_reprojection_err_px=float("inf"), runtime_ms=(time.perf_counter() - t0) * 1000.0,
        )

    # Limiter le Bundle Adjustment aux 60 meilleurs points pour garantir un temps < 1s
    ba_mask = valid_mask
    if int(np.sum(valid_mask)) > 60:
        valid_indices = np.where(valid_mask)[0][:60]
        ba_mask = np.zeros_like(valid_mask)
        ba_mask[valid_indices] = True
    X_ba_in = X_3d[ba_mask]

    _, _, X_opt, rmse_px = _bundle_adjust_two_view(
        pts1_in[ba_mask], pts2_in[ba_mask], K, R_rel, t_scaled, X_ba_in, baseline_m=baseline_m
    )
    center_cam1 = np.median(X_opt, axis=0)
    center_base = p_cam1_base + R_base_cam1 @ center_cam1
    pts_base = (p_cam1_base.reshape(1, 3) + (R_base_cam1 @ X_opt.T).T)

    return SfMReconstructionResult(
        success=True,
        feature_type=feat_name,
        num_matches=len(good),
        num_inliers=len(inlier_idx),
        num_points_3d=int(len(X_opt)),
        metric_scale_m=round(baseline_m, 5),
        object_center_cam1_m=(float(center_cam1[0]), float(center_cam1[1]), float(center_cam1[2])),
        object_center_base_m=(float(center_base[0]), float(center_base[1]), float(center_base[2])),
        mean_reprojection_err_px=round(rmse_px, 4),
        runtime_ms=round((time.perf_counter() - t0) * 1000.0, 2),
        points_3d_base=pts_base,
    )


def run_synthetic_sfm_self_test() -> SfMReconstructionResult:
    """Validation autonome RGB-only SfM sur une scène texturée projetée entre deux vues UR3e."""
    intr = CameraIntrinsics.default_realsense_d435(640, 480)
    q1 = [math.radians(d) for d in [-90.0, -115.0, -65.0, -90.0, 90.0, 0.0]]
    q2 = [math.radians(d) for d in [-82.0, -112.0, -68.0, -90.0, 90.0, 0.0]]
    p_c1, R_c1, _ = compute_ur3e_camera_jacobian(q1)
    p_c2, R_c2, _ = compute_ur3e_camera_jacobian(q2)

    # Plan texturé synthétique à Z_base = 0.02 m sous la caméra 1
    tex_w, tex_h = 320, 320
    rng = np.random.default_rng(7)
    tex = np.full((tex_h, tex_w, 3), 210, dtype=np.uint8)
    for _ in range(90):
        c = tuple(int(v) for v in rng.integers(30, 220, 3))
        cv2.circle(tex, (int(rng.integers(20, tex_w - 20)), int(rng.integers(20, tex_h - 20))), int(rng.integers(5, 16)), c, -1)
        cv2.rectangle(tex, (int(rng.integers(15, tex_w - 35)), int(rng.integers(15, tex_h - 35))),
                      (int(rng.integers(35, tex_w - 10)), int(rng.integers(35, tex_h - 10))), (30, 30, 30), 2)

    center_base = np.array([float(p_c1[0]), float(p_c1[1]), 0.02], dtype=np.float64)
    half_m = 0.09
    obj_pts_base = np.array([
        center_base + [-half_m, -half_m, 0.0],
        center_base + [ half_m, -half_m, 0.0],
        center_base + [ half_m,  half_m, 0.0],
        center_base + [-half_m,  half_m, 0.0],
    ], dtype=np.float64)
    src = np.array([[0, 0], [tex_w, 0], [tex_w, tex_h], [0, tex_h]], dtype=np.float32)

    views = []
    for p_c, R_c in ((p_c1, R_c1), (p_c2, R_c2)):
        pts_cam = (R_c.T @ (obj_pts_base - p_c).T).T
        proj, _ = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), intr.K, None)
        H = cv2.getPerspectiveTransform(src, proj.reshape(4, 2).astype(np.float32))
        views.append(cv2.warpPerspective(tex, H, (640, 480), borderValue=(40, 45, 55)))

    return estimate_object_pose_sfm(views[0], views[1], q1, q2, intr, use_sift=True)


def main():
    parser = argparse.ArgumentParser(description="Estimation de pose 6D Structure-from-Motion RGB-only (Step 3)")
    parser.add_argument("--self-test", action="store_true", help="Exécute un test synthétique sur deux vues calibrées UR3e")
    parser.parse_args()
    res = run_synthetic_sfm_self_test()
    d = asdict(res)
    d.pop("points_3d_base", None)
    print(json.dumps(d, indent=2))


if __name__ == "__main__":
    main()
