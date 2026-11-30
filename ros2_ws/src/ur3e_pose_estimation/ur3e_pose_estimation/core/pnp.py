"""PnP for a square marker: SOLVEPNP_IPPE_SQUARE (primary, both planar solutions) and
SOLVEPNP_ITERATIVE (comparison), both through cv2.solvePnPGeneric.

IPPE (Collins & Bartoli 2014) solves the plane-to-image homography in closed form and returns the
two poses that a planar target admits under perspective (the "flip" ambiguity: two orientations
mirrored about the line of sight that reproject almost identically when the marker is small, far or
seen nearly face-on). ITERATIVE minimises the reprojection error with Levenberg–Marquardt from a
homography-based initial guess and returns a single pose.

`ippe_square_lm` refines EACH IPPE candidate with Levenberg–Marquardt (cv2.solvePnPRefineLM) on the
true reprojection error. IPPE's closed form minimises an approximation of it: on our D435 data
(30/11/2026) the IPPE candidates left 0.19 px RMS where the minimum is 0.05 px. Refining both
candidates keeps the ambiguity information (if both converge to the same pose there is no real
ambiguity) and reaches the reprojection minimum.

Reprojection errors are recomputed here with cv2.projectPoints for every method, so the methods are
compared with the same measure: per-corner Euclidean error [px] and its RMS.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List

import cv2
import numpy as np

from ur3e_geometry.transforms import make_transform, matrix_to_quat
from ur3e_pose_estimation.core.marker_model import MarkerModel

METHODS = {'ippe_square': cv2.SOLVEPNP_IPPE_SQUARE, 'ippe_square_lm': cv2.SOLVEPNP_IPPE_SQUARE,
           'iterative': cv2.SOLVEPNP_ITERATIVE}
REFINE_LM = {'ippe_square_lm'}


@dataclass(frozen=True)
class PnPSolution:
    method: str
    T_cam_marker: np.ndarray     # 4×4
    rvec: np.ndarray             # (3,) OpenCV Rodrigues vector of R_cam_marker
    reproj_px: np.ndarray        # (4,) per-corner reprojection error
    rms_px: float

    @property
    def R(self) -> np.ndarray:
        return self.T_cam_marker[:3, :3]

    @property
    def t(self) -> np.ndarray:
        return self.T_cam_marker[:3, 3]

    @property
    def quat_xyzw(self) -> np.ndarray:
        return matrix_to_quat(self.R)


def reprojection_errors(K, D, object_points, T_cam_marker, image_points) -> np.ndarray:
    rvec, _ = cv2.Rodrigues(np.asarray(T_cam_marker)[:3, :3])
    proj, _ = cv2.projectPoints(np.asarray(object_points, np.float64), rvec,
                                np.asarray(T_cam_marker)[:3, 3].reshape(3, 1), K, D)
    return np.linalg.norm(proj.reshape(-1, 2) - np.asarray(image_points).reshape(-1, 2), axis=1)


def solve(method: str, corners_px, K, D, model: MarkerModel) -> List[PnPSolution]:
    """All solutions of `method`, sorted by reprojection RMS (best first). Empty if PnP fails."""
    if method not in METHODS:
        raise ValueError(f'unknown PnP method {method}; choose from {sorted(METHODS)}')
    img = np.asarray(corners_px, np.float64).reshape(4, 1, 2)
    obj = model.object_points.astype(np.float64)
    try:
        n, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            obj, img, np.asarray(K, np.float64), np.asarray(D, np.float64), flags=METHODS[method])
    except cv2.error:
        return []
    sols = []
    for rv, tv in zip(rvecs or [], tvecs or []):
        rv, tv = np.asarray(rv, float).ravel(), np.asarray(tv, float).ravel()
        if not (np.all(np.isfinite(rv)) and np.all(np.isfinite(tv))):
            continue
        if method in REFINE_LM:
            try:
                rv2, tv2 = cv2.solvePnPRefineLM(obj, img, np.asarray(K, np.float64), np.asarray(D, np.float64),
                                                rv.reshape(3, 1).copy(), tv.reshape(3, 1).copy())
                rv2, tv2 = np.asarray(rv2, float).ravel(), np.asarray(tv2, float).ravel()
                if np.all(np.isfinite(rv2)) and np.all(np.isfinite(tv2)):
                    rv, tv = rv2, tv2
            except cv2.error:
                pass
        R, _ = cv2.Rodrigues(rv)
        T = make_transform(R, tv)
        e = reprojection_errors(K, D, obj, T, img)
        sols.append(PnPSolution(method, T, rv, e, float(np.sqrt(np.mean(e ** 2)))))
    return sorted(sols, key=lambda s: s.rms_px)
