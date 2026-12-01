"""Far-distance context flicker (B1a, c04): three alternative geometric evidences of bottle neck/body, generic mode.
Compares cap rims (c01/c04/c06, best B1a candidate) with non-cap gated candidates in the cap-absent frames (c09).

  python3 far_context_investigation.py      (ur3e_perception workspace sourced; ~5 min)

Result (01/12/2026), none separates caps from clutter in generic (unknown-bottle) mode:
  1 ring support    (edge support of scaled concentric ellipses x1.2-4): caps median 0.62, NON-caps 0.88 -> clutter
  2 concentric closed contours (local fitEllipseDirect, residual <= 1.5 px): found for neither (ring too faint)
  3 ring-profile prominence (max - median support over scale): caps median 0.25, non-caps 0.48; the c09 false
    positives (0.21-0.23) equal the rejected far caps (0.24-0.28)
The far caps DO show a stable ring at x1.64-1.70 of the rim (shoulder): usable as an EXPECTED-ratio test in
known-bottle mode once B01 is measured.
"""
import glob

import cv2
import numpy as np

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.geom_cap import edge_map
from ur3e_perception.core.rim_b1 import B1Params, _edge_score, _nest_score, detect_rim_b1a

ROOT = '/home/guerbej/sigma-ur3e-group/data/perception/2026-12-01_B01_A2_validation'
P = B1Params()


def prep(img):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    edges = edge_map(gray, P.geom)
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    g = cv2.GaussianBlur(gray, (0, 0), P.geom.blur_sigma)
    return edges, dist, cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)


def profile(e, dist, gx, gy):
    return np.array([_edge_score(np.array([e[0], e[1], e[2] * s, e[3] * s, e[4]]), dist, gx, gy, P)
                     for s in np.arange(1.2, 4.0, 0.02)])


def ring_score(prof):
    return float(np.max(np.clip((prof[:, 0] - 0.15) / 0.25, 0, 1) * prof[:, 1]))


def prominence(prof):
    return float(prof[:, 0].max() - np.median(prof[:, 0]))


def contour_nest(e, edges, dist):
    h, w = edges.shape
    R = int(4.2 * e[2])
    x0, y0, x1, y1 = max(0, int(e[0]) - R), max(0, int(e[1]) - R), min(w, int(e[0]) + R), min(h, int(e[1]) + R)
    ells = []
    for c in cv2.findContours(edges[y0:y1, x0:x1], cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[0]:
        if len(c) < 25:
            continue
        pts = c.reshape(-1, 2).astype(np.float32) + [x0, y0]
        try:
            f = E.from_rotated_rect(cv2.fitEllipseDirect(pts))
        except (cv2.error, ValueError):
            continue
        if 1.1 * e[2] <= f[2] <= 4.0 * e[2] and np.mean(E.distance(f, pts[:: max(1, len(pts) // 80)])) <= 1.5 \
                and E.edge_support(f, dist, 1.5)[0] >= 0.5:
            ells.append(f)
    return _nest_score(e, ells, P)


def main():
    res = {'cap': [], 'noncap': []}
    for f in sorted(glob.glob(f'{ROOT}/B01_c09_absent_raw/images/*.png'))[::4]:
        img = cv2.imread(f)
        r = detect_rim_b1a(img, P)
        edges, dist, gx, gy = prep(img)
        for c in r.candidates:
            if c.gates_ok:
                pr = profile(c.ellipse, dist, gx, gy)
                res['noncap'].append((ring_score(pr), contour_nest(c.ellipse, edges, dist), prominence(pr)))
    for ds in ('B01_c01_top_view', 'B01_c04_far', 'B01_c06_distractors'):
        for f in sorted(glob.glob(f'{ROOT}/{ds}_raw/images/*.png'))[::6]:
            img = cv2.imread(f)
            r = detect_rim_b1a(img, P)
            if not r.candidates:
                continue
            best = max(r.candidates, key=lambda c: c.total)
            edges, dist, gx, gy = prep(img)
            pr = profile(best.ellipse, dist, gx, gy)
            res['cap'].append((ring_score(pr), contour_nest(best.ellipse, edges, dist), prominence(pr)))
    for k, name in enumerate(('ring support', 'concentric contours', 'ring prominence')):
        c, n = np.array([v[k] for v in res['cap']]), np.array([v[k] for v in res['noncap']])
        print(f'{name:20s} caps median {np.median(c):.2f} (n={len(c)}) | non-caps median {np.median(n):.2f} (n={len(n)})')


if __name__ == '__main__':
    main()
