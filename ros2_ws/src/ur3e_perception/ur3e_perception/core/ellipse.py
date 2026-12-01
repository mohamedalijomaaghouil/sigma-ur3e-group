"""Image ellipses for rim detection: one convention, conversions, conics, comparison metrics (pure, no ROS).

Convention (used by Detection.rim_ellipse and all methods):
    e = (cx, cy, a, b, theta)
    cx, cy : centre in raw image pixels (OpenCV: u right, v down, origin at the centre of the top-left pixel)
    a >= b > 0 : SEMI-axis lengths [px]
    theta in [0, pi) : angle of the MAJOR axis, from +u towards +v [rad] (clockwise on screen)
Conversions exist from OpenCV RotatedRect (fitEllipse*: full axis lengths, angle in degrees of the first axis) and
from EdgeDrawing.detectEllipses rows.

Comparison: centre error, semi-axis errors, orientation error (None when the reference is nearly circular, because
the major-axis angle is then undefined), area IoU (rasterised).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


def normalize(cx: float, cy: float, a: float, b: float, theta: float) -> np.ndarray:
    """Return (cx, cy, a, b, theta) with a >= b > 0 and theta in [0, pi)."""
    a, b = abs(float(a)), abs(float(b))
    if b > a:
        a, b, theta = b, a, theta + math.pi / 2
    if b <= 0:
        raise ValueError('ellipse semi-axes must be > 0')
    return np.array([float(cx), float(cy), a, b, float(theta) % math.pi])


def from_rotated_rect(box) -> np.ndarray:
    """OpenCV RotatedRect ((cx, cy), (w, h), angle_deg), w/h = FULL lengths of the axes along angle / angle + 90."""
    (cx, cy), (w, h), ang = box
    return normalize(cx, cy, w / 2.0, h / 2.0, math.radians(ang))


def to_rotated_rect(e) -> tuple:
    cx, cy, a, b, t = e
    return (float(cx), float(cy)), (2.0 * a, 2.0 * b), math.degrees(t)


def from_edcircles(row) -> np.ndarray:
    """EdgeDrawing.detectEllipses row: (cx, cy, radius, a, b, angle_deg); circles have radius > 0 and a = b = 0."""
    cx, cy, r, a, b, ang = (float(v) for v in row[:6])
    if r > 0:
        return normalize(cx, cy, r, r, 0.0)
    return normalize(cx, cy, a, b, math.radians(ang))


def sample(e, n: int = 360) -> np.ndarray:
    """(n, 2) points ON the ellipse (reconstructed, not measured)."""
    cx, cy, a, b, t = e
    s = np.linspace(0, 2 * math.pi, n, endpoint=False)
    c, si = math.cos(t), math.sin(t)
    x, y = a * np.cos(s), b * np.sin(s)
    return np.c_[cx + c * x - si * y, cy + si * x + c * y]


def conic(e) -> np.ndarray:
    """Symmetric 3x3 C with [u v 1] C [u v 1]^T = 0 on the ellipse (negative inside)."""
    cx, cy, a, b, t = e
    c, s = math.cos(t), math.sin(t)
    R = np.array([[c, -s], [s, c]])
    M = R @ np.diag([1 / a ** 2, 1 / b ** 2]) @ R.T
    ctr = np.array([cx, cy])
    C = np.zeros((3, 3))
    C[:2, :2] = M
    C[:2, 2] = C[2, :2] = -M @ ctr
    C[2, 2] = ctr @ M @ ctr - 1.0
    return C


def from_conic(C) -> np.ndarray:
    """Ellipse parameters from a (real, non-degenerate) ellipse conic, any scale or sign."""
    C = np.asarray(C, float)
    C = (C + C.T) / 2
    M, d = C[:2, :2], C[:2, 2]
    if np.linalg.det(M) <= 0:
        raise ValueError('conic is not an ellipse')
    ctr = -np.linalg.solve(M, d)
    k = ctr @ M @ ctr - C[2, 2]                    # (x-c)^T M (x-c) = k
    if k * np.sign(M[0, 0]) <= 0:
        raise ValueError('conic has no real points')
    w, V = np.linalg.eigh(M / k)                    # eigenvalues 1/a^2 <= 1/b^2
    a, b = 1 / math.sqrt(w[0]), 1 / math.sqrt(w[1])
    return normalize(ctr[0], ctr[1], a, b, math.atan2(V[1, 0], V[0, 0]))


def mask(e, shape) -> np.ndarray:
    """Filled ellipse as a bool mask of the given image shape (h, w)."""
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(m, [np.round(sample(e, 720) * 16).astype(np.int32)], 255, lineType=cv2.LINE_8, shift=4)
    return m > 0


def iou(e1, e2) -> float:
    pts = np.vstack([sample(e1, 72), sample(e2, 72)])
    lo = np.floor(pts.min(0)).astype(int) - 2
    hi = np.ceil(pts.max(0)).astype(int) + 2
    shift = lambda e: np.array([e[0] - lo[0], e[1] - lo[1], e[2], e[3], e[4]])  # noqa: E731
    shape = (hi[1] - lo[1] + 1, hi[0] - lo[0] + 1)
    m1, m2 = mask(shift(e1), shape), mask(shift(e2), shape)
    u = np.logical_or(m1, m2).sum()
    return float(np.logical_and(m1, m2).sum() / u) if u else 0.0


def angle_diff(t1: float, t2: float) -> float:
    """Smallest difference between two axis angles modulo pi [rad], in [0, pi/2]."""
    d = abs((t1 - t2) % math.pi)
    return min(d, math.pi - d)


def distance(e, pts) -> np.ndarray:
    """Approximate geometric distance [px] from points to the ellipse (nearest of 720 samples, ~0.01 a accuracy)."""
    s = sample(e, 720)
    p = np.asarray(pts, float).reshape(-1, 2)
    return np.sqrt(((p[:, None, :] - s[None, :, :]) ** 2).sum(-1)).min(1)


@dataclass
class EllipseError:
    center_px: float
    a_px: float                    # signed: estimate - reference
    b_px: float
    orientation_rad: Optional[float]   # None when the reference is nearly circular (axis ratio < circular_ratio)
    iou: float


def compare(est, ref, circular_ratio: float = 1.1) -> EllipseError:
    est, ref = np.asarray(est, float), np.asarray(ref, float)
    ori = None if ref[2] / ref[3] < circular_ratio else angle_diff(est[4], ref[4])
    return EllipseError(center_px=float(np.hypot(est[0] - ref[0], est[1] - ref[1])), a_px=float(est[2] - ref[2]),
                        b_px=float(est[3] - ref[3]), orientation_rad=ori, iou=iou(est, ref))


def matches(est, ref, min_iou: float = 0.80) -> bool:
    """Candidate/selection match rule used by the evaluation (documented in docs/CAP_DETECTION.md)."""
    return iou(est, ref) >= min_iou


def edge_support(e, edge_dist: np.ndarray, tol_px: float = 1.5, n: int = 180) -> Tuple[float, float]:
    """(fraction of perimeter samples with an edge within tol_px, largest angular gap [rad] without support).

    edge_dist: distance transform of the edge map (cv2.distanceTransform of the NON-edge pixels).
    """
    s = sample(e, n)
    h, w = edge_dist.shape
    inside = (s[:, 0] >= 0) & (s[:, 0] <= w - 1) & (s[:, 1] >= 0) & (s[:, 1] <= h - 1)
    sup = np.zeros(n, bool)
    idx = np.round(s[inside]).astype(int)
    sup[inside] = edge_dist[idx[:, 1], idx[:, 0]] <= tol_px
    if not sup.any():
        return 0.0, 2 * math.pi
    # largest circular run of unsupported samples
    run, best = 0, 0
    for v in np.r_[sup, sup]:
        run = 0 if v else run + 1
        best = max(best, run)
    return float(sup.mean()), min(2 * math.pi, best * 2 * math.pi / n)
