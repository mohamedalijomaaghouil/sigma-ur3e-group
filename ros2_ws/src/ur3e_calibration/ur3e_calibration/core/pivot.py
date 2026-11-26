"""Pivot calibration of a tool point (position only) by linear least squares, and TCP comparison.

Model (docs/TCP_CALIBRATION.md, section 3). A tool point P is rigidly attached to the flange
(`tool0`) at the unknown position p_tool0_tip. It is kept on a fixed point of the cell (a divot) at
the unknown position p_base_pivot while the flange orientation changes. For every recorded flange
pose T_base_tool0_i = (R_i, t_i):

    R_i p_tool0_tip + t_i = p_base_pivot

Stacked for n poses:  [R_i  -I] [p_tool0_tip; p_base_pivot] = -t_i   (3n equations, 6 unknowns)

The system is solvable only if the orientations span at least two different rotation axes.
Orientation of the TCP is NOT estimated here.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ur3e_calibration.core.rotations import matrix_to_rotvec


@dataclass
class PivotResult:
    p_tool0_tip: np.ndarray          # (3,) tool point in the flange frame, m
    p_base_pivot: np.ndarray         # (3,) fixed point in the base frame, m
    residuals: np.ndarray            # (n, 3) R_i p_tool0_tip + t_i - p_base_pivot, m
    std_tool0_tip: np.ndarray        # (3,) 1-sigma, from the least-squares covariance, m
    std_base_pivot: np.ndarray       # (3,)
    singular_values: np.ndarray      # (6,) of the stacked matrix
    rotation_spread_deg: float       # largest angle between two recorded orientations
    warnings: list = field(default_factory=list)

    @property
    def n_poses(self) -> int:
        return len(self.residuals)

    @property
    def residual_norms(self) -> np.ndarray:
        return np.linalg.norm(self.residuals, axis=1)

    @property
    def rmse(self) -> float:
        return rms(self.residual_norms)

    @property
    def condition_number(self) -> float:
        s = self.singular_values
        return float(s[0] / s[-1]) if s[-1] > 0 else float('inf')


def rms(values) -> float:
    """Root mean square of the finite values (NaN = skipped entry); NaN if there are none."""
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.sqrt(np.mean(v ** 2))) if v.size else float('nan')


def _check_poses(R, t):
    R = np.asarray(R, dtype=float)
    t = np.asarray(t, dtype=float)
    if R.ndim != 3 or R.shape[1:] != (3, 3) or t.shape != (len(R), 3):
        raise ValueError(f'expected R (n, 3, 3) and t (n, 3), got {R.shape} and {t.shape}')
    return R, t


def rotation_spread_deg(R) -> float:
    """Largest relative rotation angle between any two orientations (deg)."""
    R = np.asarray(R, dtype=float)
    best = 0.0
    for i in range(len(R)):
        for j in range(i + 1, len(R)):
            best = max(best, float(np.linalg.norm(matrix_to_rotvec(R[i].T @ R[j]))))
    return float(np.degrees(best))


def pivot_calibration(R, t, min_poses: int = 4, max_condition: float = 20.0,
                      min_spread_deg: float = 20.0) -> PivotResult:
    """Least-squares pivot calibration from flange poses T_base_tool0_i = (R[i], t[i]).

    Raises ValueError if there are fewer than `min_poses` poses or the system is rank deficient.
    Adds warnings (does not raise) for a poorly conditioned system or a small rotation spread.
    """
    R, t = _check_poses(R, t)
    n = len(R)
    if n < max(min_poses, 3):
        raise ValueError(f'pivot calibration needs at least {max(min_poses, 3)} poses, got {n}')

    A = np.zeros((3 * n, 6))
    b = np.zeros(3 * n)
    for i in range(n):
        A[3 * i:3 * i + 3, :3] = R[i]
        A[3 * i:3 * i + 3, 3:] = -np.eye(3)
        b[3 * i:3 * i + 3] = -t[i]

    x, _, rank, sv = np.linalg.lstsq(A, b, rcond=None)
    if rank < 6:
        raise ValueError('rank-deficient pivot system: orientations must use at least two rotation axes')

    p_tip, p_pivot = x[:3], x[3:]
    residuals = (A @ x - b).reshape(n, 3)

    dof = 3 * n - 6
    if dof > 0:
        sigma2 = float(residuals.ravel() @ residuals.ravel()) / dof
        cov = sigma2 * np.linalg.inv(A.T @ A)
        std = np.sqrt(np.clip(np.diag(cov), 0.0, None))
    else:
        std = np.full(6, np.nan)

    result = PivotResult(p_tip, p_pivot, residuals, std[:3], std[3:], sv, rotation_spread_deg(R))
    if result.condition_number > max_condition:
        result.warnings.append(
            f'condition number {result.condition_number:.1f} > {max_condition:g}: tilt the tool more, in several directions')
    if result.rotation_spread_deg < min_spread_deg:
        result.warnings.append(
            f'rotation spread {result.rotation_spread_deg:.1f} deg < {min_spread_deg:g} deg: estimate sensitive to noise')
    return result


def leave_one_out_errors(R, t, **kwargs) -> np.ndarray:
    """For each pose i: fit without i, then distance between the predicted tool point of pose i and
    the pivot point fitted without it (m). Measures prediction on unseen poses of the same session.

    NaN for pose i when the remaining poses cannot be solved (too few, or rank deficient once pose i
    is removed); `rms` ignores NaN entries and the caller reports how many were skipped."""
    R, t = _check_poses(R, t)
    errors = []
    for i in range(len(R)):
        keep = np.arange(len(R)) != i
        try:
            r = pivot_calibration(R[keep], t[keep], **kwargs)
        except ValueError:
            errors.append(float('nan'))
            continue
        errors.append(np.linalg.norm(R[i] @ r.p_tool0_tip + t[i] - r.p_base_pivot))
    return np.array(errors, dtype=float)


def tool_point_in_base(R, t, p_tool0_point) -> np.ndarray:
    """(n, 3) positions in the base frame of a tool point given in the flange frame."""
    R, t = _check_poses(R, t)
    return np.einsum('nij,j->ni', R, np.asarray(p_tool0_point, dtype=float)) + t


def tool_point_spread(R, t, p_tool0_point) -> dict:
    """Spread of a tool point around its centroid over poses recorded on one fixed pivot.

    A correct tool point stays on the pivot, so its spread is small. No fitting: usable to compare
    any candidate (pivot estimate, OnRobot default) on the same poses, including independent ones.
    """
    pts = tool_point_in_base(R, t, p_tool0_point)
    centroid = pts.mean(axis=0)
    d = np.linalg.norm(pts - centroid, axis=1)
    return {'centroid': centroid, 'distances': d, 'rms': rms(d), 'max': float(d.max())}


def predicted_tool_point(R_tool0_tcp, t_tool0_tcp, p_tcp_point) -> np.ndarray:
    """Position in the flange frame of a point given in a TCP frame (e.g. a pointer tip): t + R p."""
    return np.asarray(t_tool0_tcp, dtype=float) + np.asarray(R_tool0_tcp, dtype=float) @ np.asarray(p_tcp_point, dtype=float)


def compare_with_tcp(p_tool0_tip, R_tool0_tcp, t_tool0_tcp, p_tcp_point) -> dict:
    """Compare a pivot-estimated tool point with the point predicted by a reference TCP.

    p_tcp_point: the pivoted physical point expressed in the reference TCP frame (zero when the
    pivoted point is the TCP itself, the pointer offset otherwise). Both points are then the same
    physical point, expressed in the same frame (tool0).

    Returns the difference estimated - predicted in tool0 axes and in TCP axes, its norm, and the
    TCP position implied by the pivot estimate (keeping the reference TCP orientation).
    """
    R = np.asarray(R_tool0_tcp, dtype=float)
    predicted = predicted_tool_point(R, t_tool0_tcp, p_tcp_point)
    delta_tool0 = np.asarray(p_tool0_tip, dtype=float) - predicted
    return {
        'predicted_tool0': predicted,
        'delta_tool0': delta_tool0,
        'delta_tcp': R.T @ delta_tool0,
        'delta_norm': float(np.linalg.norm(delta_tool0)),
        'tcp_position_from_pivot': np.asarray(p_tool0_tip, dtype=float) - R @ np.asarray(p_tcp_point, dtype=float),
    }
