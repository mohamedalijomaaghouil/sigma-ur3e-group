"""Synthetic images of planar markers with exact ground truth (for tests and experiments).

Every value here is **synthetic** (camera, marker size, poses); none describes our hardware.

Model. A marker of side L lies in the plane z = 0 of its frame M, with the OpenCV ArUco corner
convention: corner 0 = (−L/2, +L/2), 1 = (+L/2, +L/2), 2 = (+L/2, −L/2), 3 = (−L/2, −L/2), z out of
the marker. A point of the marker plane maps to the image by the homography H = K [r1 r2 t] with
(R, t) = T_cam_marker. The marker bitmap is warped with that homography on a supersampled canvas and
box-filtered down (cv2.INTER_AREA), which approximates the area integration of a real pixel.
Ground-truth corners are computed analytically, in the OpenCV pixel-centre convention: a bitmap of
S pixels covers the continuous interval [−0.5, S − 0.5].
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

import cv2
import numpy as np

from ur3e_perception.core.aruco import marker_image


@dataclass(frozen=True)
class PinholeCamera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    @classmethod
    def centered(cls, width: int, height: int, f: float) -> 'PinholeCamera':
        return cls(width, height, f, f, (width - 1) / 2.0, (height - 1) / 2.0)


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def facing_pose(x: float, y: float, z: float, tilt_x: float = 0.0, tilt_y: float = 0.0,
                inplane: float = 0.0) -> np.ndarray:
    """T_cam_marker of a marker centred at (x, y, z) in the camera frame, facing the camera
    (marker z towards the camera, marker y up in the image), then tilted about its own x and y axes
    and rotated in its plane by `inplane` (rad)."""
    T = np.eye(4)
    T[:3, :3] = rot_x(np.pi) @ rot_x(tilt_x) @ rot_y(tilt_y) @ rot_z(inplane)
    T[:3, 3] = (x, y, z)
    return T


def marker_corners_3d(side: float) -> np.ndarray:
    h = side / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


def project(K: np.ndarray, T_cam_obj: np.ndarray, pts_obj: np.ndarray) -> np.ndarray:
    p = (T_cam_obj[:3, :3] @ pts_obj.T).T + T_cam_obj[:3, 3]
    if np.any(p[:, 2] <= 0):
        raise ValueError('point behind the camera')
    uv = (K @ (p / p[:, 2:3]).T).T
    return uv[:, :2]


@dataclass(frozen=True)
class SyntheticMarker:
    marker_id: int
    side: float                  # [m], synthetic
    T_cam_marker: np.ndarray
    dictionary: str = 'DICT_4X4_50'
    quiet_zone: float = 0.25     # white margin around the marker, fraction of the side


@dataclass
class GroundTruth:
    marker_id: int
    dictionary: str
    corners: np.ndarray          # (4, 2) [px], OpenCV order
    center: np.ndarray           # (2,) projection of the marker centre [px]
    side_px: float               # mean projected side length [px]


def _texture_to_plane(side: float, bitmap_px: int, quiet_px: int) -> np.ndarray:
    """Affine map from texture pixel (u_t, v_t, 1) to marker-plane point (X, Y, 1)."""
    s = side / bitmap_px
    # u_t = (X + L/2)/s − 0.5 + q  →  X = s (u_t + 0.5 − q) − L/2 ; v_t axis points to −Y
    return np.array([[s, 0.0, s * (0.5 - quiet_px) - side / 2.0],
                     [0.0, -s, side / 2.0 - s * (0.5 - quiet_px)],
                     [0.0, 0.0, 1.0]])


def render(camera: PinholeCamera, markers: Iterable[SyntheticMarker], background: int = 170,
           texture_seed: Optional[int] = 0, supersample: int = 4, bitmap_px: int = 600
           ) -> Tuple[np.ndarray, List[GroundTruth]]:
    """Render a grayscale uint8 image and the exact ground truth of each marker."""
    s = supersample
    W, H = camera.width * s, camera.height * s
    canvas = np.full((H, W), float(background), np.float32)
    if texture_seed is not None:  # mild low-frequency background texture, deterministic
        rng = np.random.default_rng(texture_seed)
        tex = rng.normal(0.0, 1.0, (camera.height // 16 + 2, camera.width // 16 + 2)).astype(np.float32)
        canvas += 12.0 * cv2.resize(tex, (W, H), interpolation=cv2.INTER_CUBIC)
    # high-resolution pixel p_hi = s (p + 0.5) − 0.5
    S_hi = np.array([[s, 0, (s - 1) / 2.0], [0, s, (s - 1) / 2.0], [0, 0, 1.0]])
    truths = []
    for m in markers:
        q = int(round(m.quiet_zone * bitmap_px))
        bitmap = marker_image(m.dictionary, m.marker_id, bitmap_px)
        tex = cv2.copyMakeBorder(bitmap, q, q, q, q, cv2.BORDER_CONSTANT, value=255).astype(np.float32)
        R, t = m.T_cam_marker[:3, :3], m.T_cam_marker[:3, 3]
        if t[2] <= 0:
            raise ValueError('marker behind the camera')
        H_plane = camera.K @ np.column_stack([R[:, 0], R[:, 1], t])
        H_tex = S_hi @ H_plane @ _texture_to_plane(m.side, bitmap_px, q)
        warped = cv2.warpPerspective(tex, H_tex, (W, H), flags=cv2.INTER_LINEAR,
                                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        alpha = cv2.warpPerspective(np.ones_like(tex), H_tex, (W, H), flags=cv2.INTER_LINEAR,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        canvas = canvas * (1.0 - alpha) + warped
        corners = project(camera.K, m.T_cam_marker, marker_corners_3d(m.side))
        center = project(camera.K, m.T_cam_marker, np.zeros((1, 3)))[0]
        side_px = float(np.mean(np.linalg.norm(np.roll(corners, -1, 0) - corners, axis=1)))
        truths.append(GroundTruth(m.marker_id, m.dictionary, corners, center, side_px))
    img = cv2.resize(canvas, (camera.width, camera.height), interpolation=cv2.INTER_AREA)
    return np.clip(np.round(img), 0, 255).astype(np.uint8), truths


# ---- image degradations (all deterministic given the rng) ----------------------------------------

def scale_intensity(img: np.ndarray, gain: float, offset: float = 0.0) -> np.ndarray:
    """Exposure change: I' = gain · I + offset (clipped)."""
    return np.clip(img.astype(np.float32) * gain + offset, 0, 255).astype(np.uint8)


def contrast(img: np.ndarray, c: float, mid: float = 128.0) -> np.ndarray:
    return np.clip(mid + c * (img.astype(np.float32) - mid), 0, 255).astype(np.uint8)


def illumination_gradient(img: np.ndarray, low: float, high: float = 1.0) -> np.ndarray:
    """Horizontal shading: gain varies linearly from `low` (left) to `high` (right)."""
    g = np.linspace(low, high, img.shape[1], dtype=np.float32)[None, :]
    return np.clip(img.astype(np.float32) * g, 0, 255).astype(np.uint8)


def motion_blur(img: np.ndarray, length_px: float, angle_rad: float = 0.0) -> np.ndarray:
    """Linear motion blur of the given length (box kernel along a line)."""
    if length_px <= 1.0:
        return img.copy()
    n = int(np.ceil(length_px)) | 1
    k = np.zeros((n, n), np.float32)
    c = (n - 1) / 2.0
    d = np.array([np.cos(angle_rad), np.sin(angle_rad)])
    for a in np.linspace(-length_px / 2, length_px / 2, 4 * n):
        x, y = c + a * d
        k[int(round(y)), int(round(x))] += 1.0
    k /= k.sum()
    return cv2.filter2D(img, -1, k, borderType=cv2.BORDER_REPLICATE)


def add_noise(img: np.ndarray, sigma: float, rng: np.random.Generator) -> np.ndarray:
    if sigma <= 0:
        return img.copy()
    return np.clip(img.astype(np.float32) + rng.normal(0, sigma, img.shape), 0, 255).astype(np.uint8)


def occlude_plane_region(img: np.ndarray, K: np.ndarray, T_cam_marker: np.ndarray,
                         region_xy: np.ndarray, value: int = 90) -> np.ndarray:
    """Paint a planar polygon (marker-frame (X, Y) in metres) over the image, e.g. a finger over
    one corner or a band across the bits."""
    pts3 = np.column_stack([region_xy, np.zeros(len(region_xy))])
    uv = project(K, T_cam_marker, pts3)
    out = img.copy()
    cv2.fillPoly(out, [np.round(uv * 16).astype(np.int32)], int(value), cv2.LINE_AA, shift=4)
    return out


def corner_occluder(side: float, fraction: float, corner: int = 0) -> np.ndarray:
    """Square of side `fraction`·L centred on one marker corner."""
    c = marker_corners_3d(side)[corner, :2]
    h = fraction * side / 2.0
    return c + np.array([[-h, -h], [h, -h], [h, h], [-h, h]])


def band_occluder(side: float, fraction: float) -> np.ndarray:
    """Vertical band through the marker centre covering `fraction` of its width (corners visible)."""
    h = fraction * side / 2.0
    y = 0.75 * side
    return np.array([[-h, -y], [h, -y], [h, y], [-h, y]])


def corner_errors(detected: np.ndarray, truth: np.ndarray) -> np.ndarray:
    """Euclidean error of each corner [px], same order."""
    return np.linalg.norm(np.asarray(detected) - np.asarray(truth), axis=1)


def ground_truth_by_id(truths: List[GroundTruth]) -> Dict[int, GroundTruth]:
    return {g.marker_id: g for g in truths}
