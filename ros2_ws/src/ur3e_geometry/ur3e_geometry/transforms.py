"""Rigid transforms and rotations (NumPy only).

Conventions (docs/conventions.md):
- `T_A_B` (4×4) maps coordinates in frame B to frame A: p_A = T_A_B · p_B. It is also the pose of B in A.
- Rotation matrices internally; quaternions only at boundaries, in **x, y, z, w** order with w ≥ 0.
- Rotation vectors (θu, rad) for orientation errors.

The rotation conversions use the same formulas as `ur3e_calibration.core.rotations` (TCP work, kept
unchanged); new code should import them from here.
"""
from __future__ import annotations

from typing import Iterable, Optional, Tuple

import numpy as np


def skew(v) -> np.ndarray:
    x, y, z = np.asarray(v, dtype=float)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rotvec_to_matrix(rotvec) -> np.ndarray:
    """Rodrigues: R = I + sin θ [u]× + (1 − cos θ) [u]×², with rotvec = θ u."""
    r = np.asarray(rotvec, dtype=float)
    theta = np.linalg.norm(r)
    if theta < 1e-12:
        return np.eye(3) + skew(r)
    K = skew(r / theta)
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * K @ K


def quat_to_matrix(q_xyzw) -> np.ndarray:
    q = np.asarray(q_xyzw, dtype=float)
    n = np.linalg.norm(q)
    if not np.isfinite(n) or n < 1e-12:
        raise ValueError('quaternion must be finite and non-zero')
    x, y, z, w = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R) -> np.ndarray:
    """Rotation matrix → unit quaternion (x, y, z, w), w ≥ 0 (Shepperd's method)."""
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return -q if q[3] < 0 else q


def matrix_to_rotvec(R) -> np.ndarray:
    """θu with θ in [0, π]."""
    q = matrix_to_quat(R)
    s = np.linalg.norm(q[:3])
    if s < 1e-12:
        return 2.0 * q[:3]
    return q[:3] / s * 2.0 * np.arctan2(s, q[3])


def rotation_angle(R) -> float:
    """Angle of R in rad, in [0, π] (computed from the quaternion: accurate near 0 and π)."""
    q = matrix_to_quat(R)
    return float(2.0 * np.arctan2(np.linalg.norm(q[:3]), q[3]))


def angle_between(R1, R2) -> float:
    """Geodesic distance between two rotations: angle of R1ᵀ R2 [rad]."""
    return rotation_angle(np.asarray(R1).T @ np.asarray(R2))


def is_rotation_matrix(R, tol: float = 1e-6) -> bool:
    R = np.asarray(R, dtype=float)
    return (R.shape == (3, 3) and bool(np.all(np.isfinite(R)))
            and np.allclose(R.T @ R, np.eye(3), atol=tol) and abs(np.linalg.det(R) - 1.0) < tol)


def make_transform(R, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(t, dtype=float).ravel()
    return T


def invert_transform(T) -> np.ndarray:
    """T_B_A = inv(T_A_B) with R_B_A = R_A_Bᵀ and t_B_A = −R_A_Bᵀ t_A_B."""
    T = np.asarray(T, dtype=float)
    R, t = T[:3, :3], T[:3, 3]
    return make_transform(R.T, -R.T @ t)


def transform_points(T, points) -> np.ndarray:
    """Apply T_A_B to (N, 3) points expressed in B; returns them in A."""
    P = np.asarray(points, dtype=float).reshape(-1, 3)
    T = np.asarray(T, dtype=float)
    return P @ T[:3, :3].T + T[:3, 3]


def transform_to_tq(T) -> Tuple[np.ndarray, np.ndarray]:
    T = np.asarray(T, dtype=float)
    return T[:3, 3].copy(), matrix_to_quat(T[:3, :3])


def tq_to_transform(t, q_xyzw) -> np.ndarray:
    return make_transform(quat_to_matrix(q_xyzw), t)


def average_rotations(Rs: Iterable[np.ndarray], weights: Optional[Iterable[float]] = None) -> np.ndarray:
    """Rotation average (Markley et al. 2007): the quaternion maximising Σ wᵢ (qᵀqᵢ)², i.e. the
    eigenvector of M = Σ wᵢ qᵢ qᵢᵀ with the largest eigenvalue. Insensitive to the sign of qᵢ
    (q and −q are the same rotation), unlike a plain mean of quaternions."""
    Q = np.array([matrix_to_quat(R) for R in Rs])
    if len(Q) == 0:
        raise ValueError('no rotation to average')
    w = np.ones(len(Q)) if weights is None else np.asarray(list(weights), dtype=float)
    M = (Q * w[:, None]).T @ Q
    vals, vecs = np.linalg.eigh(M)
    q = vecs[:, np.argmax(vals)]
    return quat_to_matrix(q if q[3] >= 0 else -q)


def average_transforms(Ts: Iterable[np.ndarray]):
    """Mean of rigid transforms: arithmetic mean of translations, Markley mean of rotations.
    Returns (T_mean, translation_std_m (3,), rotation_rms_rad) where the spreads are about the mean."""
    Ts = [np.asarray(T, dtype=float) for T in Ts]
    if not Ts:
        raise ValueError('no transform to average')
    t = np.array([T[:3, 3] for T in Ts])
    R_mean = average_rotations([T[:3, :3] for T in Ts])
    ang = np.array([angle_between(R_mean, T[:3, :3]) for T in Ts])
    return make_transform(R_mean, t.mean(0)), t.std(0), float(np.sqrt(np.mean(ang ** 2)))
