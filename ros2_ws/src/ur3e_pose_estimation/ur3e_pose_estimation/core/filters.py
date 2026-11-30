"""Temporal filters for SE(3) pose measurements (optional; the default output is the RAW pose).

All filters work on rotation matrices with geodesic steps (never on Euler angles or by averaging
quaternion components), and are reset after a target loss so that they never blend an old pose
into a new measurement.

- `ema`:   t ← t + α (t_k − t);  R ← R · exp(α · log(Rᵀ R_k)).  Steady-state lag on a constant
           velocity: (1 − α)/α frames.
- `window`: mean of the last N poses (Markley rotation mean).  Lag: (N − 1)/2 frames.
- `one_euro` (Casiez et al. 2012): EMA whose cut-off frequency grows with speed,
           f_c = f_min + β |v|, α = 1 / (1 + 1/(2π f_c Δt)): smooth at rest, little lag in motion.
           Separate gains for translation (β_t, per m/s) and rotation (β_r, per rad/s).
"""
from __future__ import annotations

from collections import deque
from typing import Optional

import numpy as np

from ur3e_geometry.transforms import (angle_between, average_transforms, make_transform, matrix_to_rotvec,
                                      rotvec_to_matrix)


def _geodesic(R_from, R_to, a):
    return R_from @ rotvec_to_matrix(a * matrix_to_rotvec(R_from.T @ R_to))


class PoseFilter:
    name = 'none'

    def reset(self):
        pass

    def update(self, T: np.ndarray, stamp: float) -> np.ndarray:
        return np.asarray(T, float).copy()


class EmaFilter(PoseFilter):
    name = 'ema'

    def __init__(self, alpha: float = 0.3):
        if not 0 < alpha <= 1:
            raise ValueError('alpha must be in (0, 1]')
        self.alpha, self.T = alpha, None

    def reset(self):
        self.T = None

    def update(self, T, stamp):
        T = np.asarray(T, float)
        if self.T is None:
            self.T = T.copy()
        else:
            self.T = make_transform(_geodesic(self.T[:3, :3], T[:3, :3], self.alpha),
                                    self.T[:3, 3] + self.alpha * (T[:3, 3] - self.T[:3, 3]))
        return self.T.copy()


class WindowFilter(PoseFilter):
    name = 'window'

    def __init__(self, n: int = 5):
        if n < 1:
            raise ValueError('n must be >= 1')
        self.buf = deque(maxlen=n)

    def reset(self):
        self.buf.clear()

    def update(self, T, stamp):
        self.buf.append(np.asarray(T, float))
        return average_transforms(self.buf)[0]


class OneEuroFilter(PoseFilter):
    name = 'one_euro'

    def __init__(self, min_cutoff_hz: float = 1.0, beta_t: float = 50.0, beta_r: float = 5.0, d_cutoff_hz: float = 1.0):
        self.fmin, self.beta_t, self.beta_r, self.fd = min_cutoff_hz, beta_t, beta_r, d_cutoff_hz
        self.reset()

    def reset(self):
        self.T, self.stamp, self.v, self.w = None, None, 0.0, 0.0

    @staticmethod
    def _alpha(fc, dt):
        return 1.0 / (1.0 + 1.0 / (2 * np.pi * fc * dt))

    def update(self, T, stamp):
        T = np.asarray(T, float)
        if self.T is None or stamp <= self.stamp:
            self.T, self.stamp = T.copy(), stamp
            return self.T.copy()
        dt = stamp - self.stamp
        ad = self._alpha(self.fd, dt)
        # speeds of the raw measurement relative to the filtered pose, smoothed (the "derivative" filter)
        self.v += ad * (np.linalg.norm(T[:3, 3] - self.T[:3, 3]) / dt - self.v)
        self.w += ad * (angle_between(self.T[:3, :3], T[:3, :3]) / dt - self.w)
        at = self._alpha(self.fmin + self.beta_t * self.v, dt)
        ar = self._alpha(self.fmin + self.beta_r * self.w, dt)
        self.T = make_transform(_geodesic(self.T[:3, :3], T[:3, :3], ar), self.T[:3, 3] + at * (T[:3, 3] - self.T[:3, 3]))
        self.stamp = stamp
        return self.T.copy()


def make_filter(name: str, **kw) -> PoseFilter:
    table = {'none': PoseFilter, 'ema': EmaFilter, 'window': WindowFilter, 'one_euro': OneEuroFilter}
    if name not in table:
        raise ValueError(f'unknown filter {name}; choose from {sorted(table)}')
    return table[name](**kw)


def filter_params(name: str, params: Optional[dict]) -> dict:
    keys = {'none': [], 'ema': ['alpha'], 'window': ['n'], 'one_euro': ['min_cutoff_hz', 'beta_t', 'beta_r', 'd_cutoff_hz']}
    return {k: v for k, v in (params or {}).items() if k in keys.get(name, [])}
