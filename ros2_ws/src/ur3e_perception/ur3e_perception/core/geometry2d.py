"""Planar image geometry on pixel coordinates (u right, v down, OpenCV pixel-centre convention).

All functions take and return float64 numpy arrays and have no OpenCV or ROS dependency.
"""
from __future__ import annotations

import numpy as np


def as_points(points, n: int | None = None) -> np.ndarray:
    """Return `points` as an (N, 2) float64 array; check N when `n` is given."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    if n is not None and p.shape[0] != n:
        raise ValueError(f'expected {n} points, got {p.shape[0]}')
    if not np.all(np.isfinite(p)):
        raise ValueError('points must be finite')
    return p


def homogeneous(p: np.ndarray) -> np.ndarray:
    return np.array([p[0], p[1], 1.0])


def diagonal_intersection(corners) -> np.ndarray:
    """Intersection of the diagonals (c0, c2) and (c1, c3) of a quadrilateral.

    In homogeneous coordinates the line through a and b is l = a × b and the intersection of two
    lines is x = l1 × l2. A central projection maps lines to lines and preserves incidence, so for an
    undistorted pinhole image of a planar square this point is **exactly** the image of the square's
    centre (the centroid of the four image corners is not, under perspective).
    """
    c = as_points(corners, 4)
    l1 = np.cross(homogeneous(c[0]), homogeneous(c[2]))
    l2 = np.cross(homogeneous(c[1]), homogeneous(c[3]))
    x = np.cross(l1, l2)
    scale = np.linalg.norm(l1[:2]) * np.linalg.norm(l2[:2])
    if abs(x[2]) <= 1e-12 * max(scale, 1e-300):
        raise ValueError('diagonals are parallel or degenerate')
    return x[:2] / x[2]


def signed_area(polygon) -> float:
    """Shoelace signed area in px². Positive when the vertices run clockwise **on screen**
    (because v points down, the usual counter-clockwise rule is mirrored)."""
    p = as_points(polygon)
    if p.shape[0] < 3:
        return 0.0
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def polygon_area(polygon) -> float:
    """Unsigned polygon area in px²."""
    return abs(signed_area(polygon))


def is_convex(polygon) -> bool:
    """True when the polygon is strictly convex (all turns have the same sign)."""
    p = as_points(polygon)
    if p.shape[0] < 3:
        return False
    d = np.roll(p, -1, axis=0) - p
    cross = d[:, 0] * np.roll(d[:, 1], -1) - d[:, 1] * np.roll(d[:, 0], -1)
    return bool(np.all(cross > 0) or np.all(cross < 0))


def bounding_box(points) -> np.ndarray:
    """Axis-aligned box (u_min, v_min, u_max, v_max) in px."""
    p = as_points(points)
    return np.array([p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()])


def side_lengths(polygon) -> np.ndarray:
    p = as_points(polygon)
    return np.linalg.norm(np.roll(p, -1, axis=0) - p, axis=1)
