"""Synthetic bottle-cap images with EXACT rim ground truth (pure, no ROS), for tests and parameter studies.

Geometry (cap frame): origin at the centre of the cap's top rim, +z out of the cap top. The cap is a cylinder of
radius `rim_radius_m` from z = 0 down to z = -cap_height_m; a neck (radius neck_radius_m) and a bottle body (radius
body_radius_m) continue along -z. The camera pose is cam_T_cap (R, t). Rendering is a painter's model valid when the
camera sees the cap top (camera on the +z side): bottle body, neck, cap side wall (with optional knurl lines), top
face, then optional specular highlight (on the top face), distractor ellipses and an occluder polygon.

Ground truth: the rim ellipse is computed EXACTLY by projecting the top circle's conic through the plane homography
H = K [r1 r2 t]: C_img = H^-T diag(1, 1, -r^2) H^-1. The projection of the circle centre (K t) is also returned; it
differs from the ellipse centre under perspective.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from ur3e_perception.core import ellipse as E

D435_640_K = np.array([[606.0, 0.0, 320.0], [0.0, 606.0, 240.0], [0.0, 0.0, 1.0]])   # typical; use camera_info when known


def look_at_pose(distance_m: float, tilt_deg: float, azimuth_deg: float = 0.0,
                 target_offset_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Tuple[np.ndarray, np.ndarray]:
    """cam_R_cap, cam_t_cap for a camera at `distance_m` from the rim centre, `tilt_deg` away from the cap axis,
    looking at the rim centre + offset (in the cap frame)."""
    t, p = math.radians(tilt_deg), math.radians(azimuth_deg)
    pos = distance_m * np.array([math.sin(t) * math.cos(p), math.sin(t) * math.sin(p), math.cos(t)])
    z = np.asarray(target_offset_m, float) - pos
    z /= np.linalg.norm(z)
    up = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R_cap_cam = np.column_stack([x, y, z])
    return R_cap_cam.T, -R_cap_cam.T @ pos


@dataclass
class CapScene:
    cam_R_cap: np.ndarray
    cam_t_cap: np.ndarray
    K: np.ndarray = field(default_factory=lambda: D435_640_K.copy())
    size: Tuple[int, int] = (640, 480)
    rim_radius_m: float = 0.015
    cap_height_m: float = 0.018
    neck_radius_m: float = 0.013
    neck_length_m: float = 0.015
    body_radius_m: float = 0.035
    body_length_m: float = 0.15
    background_bgr: Tuple[int, int, int] = (90, 90, 90)
    cap_top_bgr: Tuple[int, int, int] = (90, 40, 20)
    cap_side_bgr: Tuple[int, int, int] = (70, 30, 15)
    bottle_bgr: Tuple[int, int, int] = (230, 200, 150)
    bottle_alpha: float = 0.35
    knurl: bool = True
    highlight: Optional[Tuple[float, float, float, float]] = None   # on the top face: (x, y, semi-axis, aspect) [m]
    distractors: List[Tuple[float, float, float, float, float, Tuple[int, int, int]]] = field(default_factory=list)
    occluder: Optional[np.ndarray] = None                           # (N, 2) image polygon
    blur_sigma: float = 0.7
    noise_sigma: float = 2.0
    seed: int = 0


def _project(scene: CapScene, X: np.ndarray) -> np.ndarray:
    Xc = (scene.cam_R_cap @ X.T).T + scene.cam_t_cap
    uv = (scene.K @ Xc.T).T
    return uv[:, :2] / uv[:, 2:3]


def _circle(r: float, z: float, n: int = 180) -> np.ndarray:
    s = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[r * np.cos(s), r * np.sin(s), np.full(n, z)]


def rim_ellipse_exact(scene: CapScene) -> np.ndarray:
    R, t = scene.cam_R_cap, scene.cam_t_cap
    H = scene.K @ np.column_stack([R[:, 0], R[:, 1], t])
    Hi = np.linalg.inv(H)
    return E.from_conic(Hi.T @ np.diag([1.0, 1.0, -scene.rim_radius_m ** 2]) @ Hi)


def _fill(img, pts, colour, alpha=1.0):
    poly = np.round(pts * 16).astype(np.int32)
    if alpha >= 1.0:
        cv2.fillPoly(img, [poly], colour, lineType=cv2.LINE_AA, shift=4)
        return
    layer = img.copy()
    cv2.fillPoly(layer, [poly], colour, lineType=cv2.LINE_AA, shift=4)
    cv2.addWeighted(layer, alpha, img, 1 - alpha, 0, dst=img)


def _hull(pts):
    return cv2.convexHull(pts.astype(np.float32)).reshape(-1, 2)


def render(scene: CapScene):
    """(image BGR uint8, ground truth dict)."""
    w, h = scene.size
    rng = np.random.default_rng(scene.seed)
    img = np.full((h, w, 3), scene.background_bgr, np.uint8)
    cam_pos_cap = -scene.cam_R_cap.T @ scene.cam_t_cap
    top_visible = cam_pos_cap[2] > 0
    hc, nl, bl = scene.cap_height_m, scene.neck_length_m, scene.body_length_m
    # bottle body and neck (transparent), cap side wall, top face
    body = _hull(np.vstack([_project(scene, _circle(scene.body_radius_m, -hc - nl - 0.02)),
                            _project(scene, _circle(scene.body_radius_m, -hc - nl - bl))]))
    shoulder = _hull(np.vstack([_project(scene, _circle(scene.neck_radius_m, -hc - nl)),
                                _project(scene, _circle(scene.body_radius_m, -hc - nl - 0.02))]))
    neck = _hull(np.vstack([_project(scene, _circle(scene.neck_radius_m, -hc)),
                            _project(scene, _circle(scene.neck_radius_m, -hc - nl))]))
    for poly in (body, shoulder, neck):
        _fill(img, poly, scene.bottle_bgr, scene.bottle_alpha)
    top = _project(scene, _circle(scene.rim_radius_m, 0.0, 360))
    bot = _project(scene, _circle(scene.rim_radius_m, -hc, 360))
    _fill(img, _hull(np.vstack([top, bot])), scene.cap_side_bgr)
    if scene.knurl:
        n = 72
        s = np.linspace(0, 2 * math.pi, n, endpoint=False)
        normals = np.c_[np.cos(s), np.sin(s), np.zeros(n)]
        P_top = np.c_[scene.rim_radius_m * np.cos(s), scene.rim_radius_m * np.sin(s), np.zeros(n)]
        front = ((cam_pos_cap - P_top) * normals).sum(1) > 0       # side-wall points facing the camera
        a, b = _project(scene, P_top), _project(scene, P_top - [0, 0, hc])
        dark = tuple(max(0, int(c * 0.6)) for c in scene.cap_side_bgr)
        for k in np.nonzero(front)[0]:
            cv2.line(img, tuple(np.round(a[k]).astype(int)), tuple(np.round(b[k]).astype(int)), dark, 1, cv2.LINE_AA)
    if top_visible:
        _fill(img, top, scene.cap_top_bgr)
    if scene.highlight is not None and top_visible:
        x, y, r, asp = scene.highlight
        s = np.linspace(0, 2 * math.pi, 72, endpoint=False)
        hl = np.c_[x + r * np.cos(s), y + r * asp * np.sin(s), np.zeros(72)]
        layer = np.zeros_like(img)
        _fill(layer, _project(scene, hl), (255, 255, 255))
        layer = cv2.GaussianBlur(layer, (0, 0), 1.5)
        img = np.maximum(img, layer)
    for (u, v, a_, b_, th, col) in scene.distractors:
        cv2.ellipse(img, ((u, v), (2 * a_, 2 * b_), math.degrees(th)), col, -1, cv2.LINE_AA)
    rim = rim_ellipse_exact(scene)
    visible_frac = 1.0 if top_visible else 0.0
    if scene.occluder is not None:
        cv2.fillPoly(img, [np.round(scene.occluder).astype(np.int32)], (150, 170, 200), cv2.LINE_AA)
        pts = E.sample(rim, 360).astype(np.float32)
        occ = np.array([cv2.pointPolygonTest(scene.occluder.astype(np.float32), (float(p[0]), float(p[1])), False) >= 0
                        for p in pts])
        visible_frac *= 1.0 - occ.mean()
    if scene.blur_sigma > 0:
        img = cv2.GaussianBlur(img, (0, 0), scene.blur_sigma)
    if scene.noise_sigma > 0:
        img = np.clip(img + rng.normal(0, scene.noise_sigma, img.shape), 0, 255).astype(np.uint8)
    c_proj = _project(scene, np.zeros((1, 3)))[0]
    gt = dict(rim_ellipse=rim, rim_visible_frac=float(visible_frac), top_visible=bool(top_visible),
              circle_centre_px=c_proj, ellipse_centre_offset_px=float(np.hypot(*(c_proj - rim[:2]))))
    return img, gt
