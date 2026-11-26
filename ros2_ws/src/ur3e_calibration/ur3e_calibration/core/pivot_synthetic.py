"""Synthetic pivot data with a known tool point, for tests and offline validation only.

Every value produced here is synthetic; nothing describes our real gripper.
"""
from __future__ import annotations

import numpy as np

from ur3e_calibration.core.rotations import rotvec_to_matrix


def synthetic_pivot_poses(p_tool0_tip, p_base_pivot, n_poses: int = 12, max_tilt_deg: float = 30.0,
                          max_spin_deg: float = 45.0, R_nominal=None, sigma_t: float = 0.0,
                          sigma_r_deg: float = 0.0, sigma_pivot: float = 0.0, seed: int = 0,
                          tilt_axes=None):
    """Flange poses (R (n, 3, 3), t (n, 3)) that keep p_tool0_tip on p_base_pivot.

    Orientations: R_nominal, then a spin about the tool z axis (+-max_spin_deg) and a tilt about a
    random horizontal axis (up to max_tilt_deg). `tilt_axes` (list of 3-vectors in the tool frame)
    restricts the tilts, e.g. to a single axis for degenerate tests.
    Noise (Gaussian, per axis): sigma_t on recorded positions (m), sigma_r_deg on recorded
    orientations, sigma_pivot on where the tip actually sits in the divot at each pose (m).
    """
    rng = np.random.default_rng(seed)
    p_tip = np.asarray(p_tool0_tip, dtype=float)
    pivot = np.asarray(p_base_pivot, dtype=float)
    # Default: tool z pointing down in the base frame (pi about x).
    R0 = np.diag([1.0, -1.0, -1.0]) if R_nominal is None else np.asarray(R_nominal, dtype=float)

    Rs, ts = [], []
    for i in range(n_poses):
        spin = np.radians(rng.uniform(-max_spin_deg, max_spin_deg))
        if tilt_axes is None:
            a = rng.uniform(0, 2 * np.pi)
            axis = np.array([np.cos(a), np.sin(a), 0.0])
        else:
            axis = np.asarray(tilt_axes[i % len(tilt_axes)], dtype=float)
            axis = axis / np.linalg.norm(axis)
        tilt = np.radians(rng.uniform(0.3, 1.0) * max_tilt_deg) * rng.choice([-1.0, 1.0])
        R_true = R0 @ rotvec_to_matrix(axis * tilt) @ rotvec_to_matrix([0.0, 0.0, spin])
        pivot_i = pivot + rng.normal(0.0, sigma_pivot, 3)
        t_true = pivot_i - R_true @ p_tip
        R_meas = R_true @ rotvec_to_matrix(rng.normal(0.0, np.radians(sigma_r_deg), 3))
        t_meas = t_true + rng.normal(0.0, sigma_t, 3)
        Rs.append(R_meas)
        ts.append(t_meas)
    return np.array(Rs), np.array(ts)
