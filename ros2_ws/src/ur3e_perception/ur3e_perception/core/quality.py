"""Edge support of a detected square marker: an image check that is independent of PnP.

The detected quadrilateral claims that, along each edge, the marker's black border lies just inside
and the white quiet zone just outside. We sample the grey image at N points per edge (up to 2 % of
the edge length from the corners), a quarter of a border cell inside (d = 0.25 · side / (n_bits + 2),
at least 1 px) and the same distance outside, and normalise with the marker's own levels
(b = median inside, w = median outside):

    a_in = (I_in − b) / (w − b),   a_out = (I_out − b) / (w − b)

A sample supports the edge when a_in < `max_inside` and a_out > `min_outside`. The score is the
**smallest** fraction over the 4 edges, so one bad edge is enough to lower it. A finger over a corner,
a corner placed on the occluder's outline, or an edge that does not follow the real border all
lower the score, even when the 4 corners still fit a square well (small reprojection error).
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ur3e_perception.core.geometry2d import as_points


@dataclass(frozen=True)
class EdgeSupport:
    score: float                 # min over edges of the supported fraction, in [0, 1]
    per_edge: np.ndarray         # (4,) supported fraction of each edge c_i → c_{i+1}
    contrast: float              # w − b [grey levels]
    offset_px: float             # sampling distance from the edge


def edge_support(gray: np.ndarray, corners, n_bits: int, samples_per_edge: int = 24,
                 min_contrast: float = 20.0, max_inside: float = 0.4, min_outside: float = 0.6,
                 end_margin: float = 0.02, offset_cells: float = 0.25) -> EdgeSupport:
    """Tuning (synthetic, 30 trials each; 5th percentile / median score): clean 1.00/1.00, 25 px marker
    0.96/1.00, 6 px blur 1.00/1.00, 10 % corner occlusion (corner off by ≈ 6.5 px) 0.60/0.71,
    20 % occlusion 0.38/0.46. Sampling half a cell from the edge or skipping the corner regions
    missed the 10 % case (0.92)."""
    if gray.ndim != 2:
        raise ValueError('gray image expected')
    c = as_points(corners, 4)
    centroid = c.mean(0)
    sides = np.linalg.norm(np.roll(c, -1, 0) - c, axis=1)
    d = max(1.0, offset_cells * float(np.mean(sides)) / (n_bits + 2))
    t = np.linspace(end_margin, 1.0 - end_margin, samples_per_edge)
    pin, pout = [], []
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        e = (b - a) / max(np.linalg.norm(b - a), 1e-9)
        n = np.array([-e[1], e[0]])
        if np.dot(n, 0.5 * (a + b) - centroid) < 0:   # outward normal
            n = -n
        p = a + np.outer(t, b - a)
        pin.append(p - d * n)
        pout.append(p + d * n)
    pin, pout = np.vstack(pin), np.vstack(pout)
    pts = np.vstack([pin, pout]).astype(np.float32)
    vals = cv2.remap(gray.astype(np.float32), pts[:, 0].reshape(1, -1), pts[:, 1].reshape(1, -1),
                     cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).ravel()
    I_in, I_out = vals[:len(pin)], vals[len(pin):]
    black, white = float(np.median(I_in)), float(np.median(I_out))
    contrast = white - black
    if contrast < min_contrast:
        return EdgeSupport(0.0, np.zeros(4), contrast, d)
    ok = ((I_in - black) / contrast < max_inside) & ((I_out - black) / contrast > min_outside)
    per_edge = ok.reshape(4, samples_per_edge).mean(1)
    return EdgeSupport(float(per_edge.min()), per_edge, contrast, d)
