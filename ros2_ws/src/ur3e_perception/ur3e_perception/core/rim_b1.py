"""Cap-rim detector B1a: EDCircles candidates + geometry-based selection (colour-independent, pure, no ROS).

Candidate generation = R2 (EDCircles, core/geom_cap.py). B1a only changes the SELECTION, so its gain over R2 is a pure
selection gain. Every candidate gets soft scores in [0, 1] (weights configurable; none is a hard perspective rule):

  edge      share of the rim with an edge whose gradient is aligned with the ellipse normal (|cos| >= grad_cos)
  coverage  1 - largest unsupported angular gap / 2 pi
  size      plausible semi-major axis: generic pixel range (unknown bottle) or f * r / Z over a distance range (known)
  shape     axis-ratio plausibility (b / a)
  interior  a cap top is a fairly uniform surface: few edge pixels inside the (shrunk) ellipse; an ellipse that
            CONTAINS the cap (neck ring, shoulder, body) has the cap's edges inside
  nest      bottle context: a larger, roughly concentric candidate of similar shape (neck/shoulder around the rim);
            expected diameter ratios in known-bottle mode
  lines     cylinder/bottle context: long straight edges roughly along the projected axis (ellipse minor-axis
            direction) beside the rim (cap side, bottle body); neutral (0.5) for nearly circular ellipses, whose
            minor-axis direction is undefined. Also gives Detection.bottle_axis.

Decision: hard gates only on minimal edge support, coverage and size; weighted mean of the scores; the best candidate
is accepted if its score >= min_score and no DIFFERENT object (IoU < 0.5 with it) scores within ambiguity_margin;
otherwise no detection, with the reason (no_candidates | gates | low_score | ambiguous). B1b (weak-rim recovery
inside cap silhouettes) is not implemented here.
"""
from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.detection import Detection, DetectionFrame
from ur3e_perception.core.geom_cap import GeomParams, _candidates_r2, edge_drawing, edge_map

SCORES = ('edge', 'coverage', 'size', 'shape', 'interior', 'nest', 'lines')


@dataclass
class B1Params:
    mode: str = 'generic'                       # 'generic' (unknown bottle) | 'known'
    # weights of the soft scores (normalised); 0 disables a score
    # context (nest, lines) weighted so that an isolated ellipse WITHOUT bottle evidence stays below min_score:
    # a perfect lone disc scores 0.2 + 0.1 + 0.05 + 0.05 + 0.2 + 0 + 0.15 * 0.5 = 0.675 < 0.70
    weights: Dict[str, float] = field(default_factory=lambda: dict(edge=0.20, coverage=0.10, size=0.05, shape=0.05,
                                                                   interior=0.20, nest=0.25, lines=0.15))
    # gates and decision
    min_edge: float = 0.35
    min_coverage: float = 0.40
    min_score: float = 0.70
    ambiguity_margin: float = 0.05
    # edge score
    support_tol_px: float = 1.5
    grad_cos: float = 0.7
    # size: generic pixel range (semi-major) with soft ramps
    a_min_px: float = 10.0
    a_max_frac: float = 0.35                    # of min(image width, height)
    size_ramp: float = 0.25                     # relative soft margin outside the range
    # size: known bottle (metric), needs the focal length
    rim_diameter_mm: Optional[float] = None
    neck_diameter_mm: Optional[float] = None
    body_diameter_mm: Optional[float] = None
    distance_range_m: Tuple[float, float] = (0.12, 0.80)
    # shape
    ratio_low: float = 0.2                      # b/a at which the shape score is 0 ...
    ratio_ok: float = 0.4                       # ... and 1 from here on
    # interior
    interior_scale: float = 0.75
    interior_density_ref: float = 0.05          # edge-pixel density giving score 0
    # nest
    nest_ratio: Tuple[float, float] = (1.10, 4.0)
    nest_centre_tol: float = 0.35               # x larger semi-major axis
    nest_ratio_tol: float = 0.30                # relative, known-bottle expected ratios
    # lines
    line_min_len: float = 1.0                   # x semi-major axis
    line_angle_deg: float = 20.0
    line_dist: Tuple[float, float] = (0.6, 4.0) # perpendicular distance from the centre, x semi-major axis
    near_circular: float = 0.9                  # b/a above which the axis direction is undefined (lines -> 0.5)
    geom: GeomParams = field(default_factory=GeomParams)

    def validate(self) -> 'B1Params':
        if self.mode not in ('generic', 'known'):
            raise ValueError("mode must be 'generic' or 'known'")
        if self.mode == 'known' and not self.rim_diameter_mm:
            raise ValueError('known-bottle mode needs rim_diameter_mm')
        if set(self.weights) - set(SCORES) or sum(self.weights.values()) <= 0:
            raise ValueError(f'weights must be a non-empty subset of {SCORES}')
        self.geom.validate()
        return self


def load_b1_params(path=None, **overrides) -> B1Params:
    raw = {}
    if path:
        doc = yaml.safe_load(Path(path).read_text()) or {}
        raw = dict(doc.get('rim_b1', {}))
        if 'geom' not in raw and 'geom_cap' in doc:
            raw['geom'] = doc['geom_cap']           # one profile file: geom_cap (generation) + rim_b1 (selection)
    raw.update(overrides)
    g = raw.pop('geom', None)
    unknown = set(raw) - {f.name for f in fields(B1Params)}
    if unknown:
        raise ValueError(f'unknown B1 parameters: {sorted(unknown)}')
    for k in ('distance_range_m', 'nest_ratio', 'line_dist'):
        if k in raw:
            raw[k] = tuple(raw[k])
    p = B1Params(**raw, geom=GeomParams(**g) if g else GeomParams())
    return p.validate()


def save_b1_params(p: B1Params, path, meta: Optional[dict] = None) -> Path:
    d = asdict(p.validate())
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {'rim_b1': d}
    if meta:
        doc['meta'] = meta
    path.write_text(yaml.safe_dump(doc, sort_keys=False))
    return path


def _ramp(x, lo, hi):
    return float(np.clip((x - lo) / (hi - lo), 0.0, 1.0)) if hi > lo else float(x >= hi)


@dataclass
class ScoredCandidate:
    ellipse: np.ndarray
    scores: Dict[str, float]
    total: float
    gates_ok: bool
    gate_reason: str
    bottle_axis: Optional[np.ndarray] = None


@dataclass
class B1Result:
    frame: DetectionFrame
    candidates: List[ScoredCandidate]
    selected: Optional[ScoredCandidate]
    reason: str                                   # '' when a rim is accepted
    edges: np.ndarray = field(repr=False)


def _edge_score(e, edges_dist, gx, gy, p: B1Params):
    s = E.sample(e, 180)
    h, w = edges_dist.shape
    ins = (s[:, 0] >= 0) & (s[:, 0] <= w - 1) & (s[:, 1] >= 0) & (s[:, 1] <= h - 1)
    ok = np.zeros(len(s), bool)
    idx = np.round(s[ins]).astype(int)
    near = edges_dist[idx[:, 1], idx[:, 0]] <= p.support_tol_px
    # ellipse normal at the samples (gradient of the conic)
    C = E.conic(e)
    hom = np.c_[s[ins], np.ones(ins.sum())]
    n = (hom @ C)[:, :2]
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    g = np.c_[gx[idx[:, 1], idx[:, 0]], gy[idx[:, 1], idx[:, 0]]]
    gn = np.linalg.norm(g, axis=1)
    cos = np.abs((g * n).sum(1)) / (gn + 1e-12)
    ok[ins] = near & (cos >= p.grad_cos)
    if not ok.any():
        return 0.0, 0.0
    run = best = 0
    for v in np.r_[ok, ok]:
        run = 0 if v else run + 1
        best = max(best, run)
    return float(ok.mean()), float(1.0 - min(best, len(ok)) / len(ok))


def _size_range(p: B1Params, shape, fx: Optional[float]):
    if p.mode == 'known' and fx:
        r_px = fx * (p.rim_diameter_mm / 2000.0)
        return r_px / p.distance_range_m[1], r_px / p.distance_range_m[0]
    return p.a_min_px, p.a_max_frac * min(shape[:2])


def _size_score(a, lo, hi, ramp):
    if lo <= a <= hi:
        return 1.0
    if a < lo:
        return _ramp(a, lo * (1 - ramp), lo)
    return 1.0 - _ramp(a, hi, hi * (1 + ramp))


def _interior_score(e, edges, p: B1Params):
    inner = np.array([e[0], e[1], e[2] * p.interior_scale, e[3] * p.interior_scale, e[4]])
    m = E.mask(inner, edges.shape)
    area = m.sum()
    if area < 10:
        return 0.5
    dens = float((edges[m] > 0).mean())
    return float(np.clip(1.0 - dens / p.interior_density_ref, 0.0, 1.0))


def _nest_score(e, others, p: B1Params):
    if p.mode == 'known' and p.rim_diameter_mm and (p.neck_diameter_mm or p.body_diameter_mm):
        targets = [d / p.rim_diameter_mm for d in (p.neck_diameter_mm, p.body_diameter_mm) if d]
        ok_ratio = lambda r: any(abs(r - t) <= p.nest_ratio_tol * t for t in targets)   # noqa: E731
    else:
        ok_ratio = lambda r: p.nest_ratio[0] <= r <= p.nest_ratio[1]                     # noqa: E731
    best = 0.0
    for o in others:
        r = o[2] / e[2]
        if not ok_ratio(r):
            continue
        d = math.hypot(o[0] - e[0], o[1] - e[1]) / o[2]
        if d > p.nest_centre_tol:
            continue
        shape_sim = 1.0 - min(1.0, abs(o[3] / o[2] - e[3] / e[2]) / 0.3)
        best = max(best, (1.0 - d / p.nest_centre_tol) * 0.5 + 0.5 * shape_sim)
    return best


def _lines_score(e, lines, p: B1Params):
    if e[3] / e[2] >= p.near_circular or lines is None or not len(lines):
        return 0.5, None
    t = e[4] + math.pi / 2                          # minor-axis direction = projected cylinder axis (approximate)
    axis = np.array([math.cos(t), math.sin(t)])
    perp = np.array([-axis[1], axis[0]])
    sides, dirs = set(), []
    for x1, y1, x2, y2 in lines:
        v = np.array([x2 - x1, y2 - y1], float)
        L = np.linalg.norm(v)
        if L < p.line_min_len * e[2]:
            continue
        if abs(v @ axis) / L < math.cos(math.radians(p.line_angle_deg)):
            continue
        mid = np.array([(x1 + x2) / 2 - e[0], (y1 + y2) / 2 - e[1]])
        dperp = mid @ perp
        if not (p.line_dist[0] * e[2] <= abs(dperp) <= p.line_dist[1] * e[2]):
            continue
        sides.add(np.sign(dperp))
        dirs.append(np.sign(mid @ axis) * axis)       # from the rim towards the line (towards the bottle)
    score = {0: 0.0, 1: 0.6}.get(len(sides), 1.0)
    bax = None
    if dirs:
        m = np.mean(dirs, axis=0)
        if np.linalg.norm(m) > 0.5:
            bax = m / np.linalg.norm(m)
    return score, bax


def detect_rim_b1a(image_bgr: np.ndarray, p: B1Params, fx: Optional[float] = None, stamp=None,
                   frame_id: str = '') -> B1Result:
    t0 = time.perf_counter()
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr
    edges = edge_map(gray, p.geom)
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    g = cv2.GaussianBlur(gray, (0, 0), p.geom.blur_sigma) if p.geom.blur_sigma > 0 else gray
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    ed = edge_drawing(gray, p.geom)                                  # ONE EdgeDrawing run: ellipses + lines
    raw = _candidates_r2(gray, edges, dist, p.geom, ed=ed)          # = R2 candidate generation
    lines = ed.detectLines()
    lines = None if lines is None else lines.reshape(-1, 4)
    lo, hi = _size_range(p, gray.shape, fx)
    ells = [c.ellipse for c in raw]
    scored = []
    for i, c in enumerate(raw):
        e = c.ellipse
        s_edge, s_cov = _edge_score(e, dist, gx, gy, p)
        s_lines, bax = _lines_score(e, lines, p)
        sc = dict(edge=s_edge, coverage=s_cov, size=_size_score(e[2], lo, hi, p.size_ramp),
                  shape=_ramp(e[3] / e[2], p.ratio_low, p.ratio_ok), interior=_interior_score(e, edges, p),
                  nest=_nest_score(e, [o for j, o in enumerate(ells) if j != i], p), lines=s_lines)
        wsum = sum(p.weights.values())
        total = sum(p.weights.get(k, 0.0) * v for k, v in sc.items()) / wsum
        reason = ('edge' if s_edge < p.min_edge else 'coverage' if s_cov < p.min_coverage
                  else 'size' if sc['size'] <= 0 else '')
        scored.append(ScoredCandidate(e, sc, float(total), not reason, reason, bax))
    ok = sorted([c for c in scored if c.gates_ok], key=lambda c: -c.total)
    sel, why = None, ''
    if not scored:
        why = 'no_candidates'
    elif not ok:
        why = 'gates'
    elif ok[0].total < p.min_score:
        why = 'low_score'
    else:
        rivals = [c for c in ok[1:] if E.iou(c.ellipse, ok[0].ellipse) < 0.5 and c.total >= ok[0].total - p.ambiguity_margin]
        if rivals:
            why = 'ambiguous'
        else:
            sel = ok[0]
    dets = []
    if sel is not None:
        band = np.zeros_like(edges)
        cv2.polylines(band, [np.round(E.sample(sel.ellipse) * 16).astype(np.int32)], True, 255,
                      thickness=max(1, int(round(2 * p.support_tol_px))), lineType=cv2.LINE_8, shift=4)
        ys, xs = np.nonzero(band & edges)
        dets.append(Detection(method='classical', label='cap', score=sel.total, rim_ellipse=sel.ellipse,
                              rim_points=np.c_[xs, ys].astype(float) if len(xs) else None, rim_score=sel.total,
                              rim_valid=True, bottle_axis=sel.bottle_axis))
    h, w = gray.shape[:2]
    frame = DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h), method='classical_geom_B1a',
                           detections=dets, processing_time_s=time.perf_counter() - t0,
                           rejected_candidates=len(scored) - len(dets))
    return B1Result(frame=frame, candidates=scored, selected=sel, reason=why, edges=edges)


# ---------------------------------------------------------------------------------------------------------------------
# B1b: B1a + localized weak-rim recovery (tilted caps). Runs only when B1a accepts nothing; B1a stays unchanged.
#
# Seeds (geometry only), two kinds:
#  - SILHOUETTE seeds: EDCircles candidates B1a did not accept (often the whole tilted cap: top + side). The rim must
#    lie strictly inside AND share 25-75 % of its perimeter with the seed boundary (in a tilted view the far rim half
#    IS the silhouette's far boundary).
#  - ARC seeds: ellipses fitted to long curved EdgeDrawing segments (the strong far rim half often survives as one
#    arc): rim hypotheses refined at similar size with the local edges.
# A hypothesis matching any silhouette seed (IoU >= max_iou_with_seed) is rejected: the silhouette is never the rim.
# CYLINDER CONSISTENCY (gate, with tolerances; approximate under perspective): a recovered rim must fit inside some
# silhouette seed like the top of a short cylinder: same width (silhouette major axis ~ rim major axis, because the
# side lines are tangent at the rim's major-axis ends), longer minor axis, centre offset along the minor-axis
# direction, similar major-axis direction (when not near-circular). Arc seeds only propose hypotheses; they must
# pass the same test against a silhouette seed (no silhouette -> no recovery). For each seed, in a local ROI: CLAHE on L (Lab),
# multi-channel gradient (max over L, a, b), adaptive local Canny (percentile thresholds per channel, union). RANSAC
# ellipse on the local edge points INSIDE the seed (5-point direct fits, Sampson distance + gradient/normal
# consistency), refit on inliers. Verification: local edge support, angular coverage, inlier RMS, area ratio to the
# seed (strictly inside: the whole silhouette is NEVER returned as the rim), b/a not larger than the seed's,
# ambiguity between distinct hypotheses. Then the SAME scoring as B1a (local edge/coverage replace the global ones).
# ---------------------------------------------------------------------------------------------------------------------

@dataclass
class B1bParams:
    seed_min_arc_px: float = 40.0            # min length of an EdgeDrawing segment used as an arc seed
    seed_fit_rms_px: float = 1.5             # max residual of the seed arc fit
    max_seeds: int = 6
    shared_arc: Tuple[float, float] = (0.25, 0.75)   # silhouette seeds: share of the rim on the seed boundary
    shared_tol_px: float = 2.0
    arc_area_ratio: Tuple[float, float] = (0.6, 1.15)  # arc seeds: rim area / seed area
    cyl_width_tol: float = 0.15              # |a_sil - a_rim| / a_rim
    cyl_min_extra: float = 0.08              # b_sil >= b_rim * (1 + this)
    cyl_lateral_tol: float = 0.20            # centre offset across the axis, x a_rim
    roi_scale: float = 1.6                   # ROI = seed bbox x this
    clahe_clip: float = 3.0
    canny_hi_pct: float = 85.0               # local adaptive threshold (percentile of each channel's gradient)
    canny_lo_ratio: float = 0.4
    ransac_iters: int = 200
    inlier_px: float = 1.5
    grad_cos: float = 0.7
    min_support: float = 0.55                # share of the rim with consistent local edges
    min_coverage: float = 0.60
    max_rms_px: float = 1.2
    area_ratio: Tuple[float, float] = (0.30, 0.92)   # rim area / seed area: strictly smaller than the silhouette
    max_iou_with_seed: float = 0.85                  # never return the seed (silhouette) itself
    ambiguity_ratio: float = 0.90
    seed_inflate: float = 1.15               # edge points considered: inside the seed ellipse scaled by this
    rng_seed: int = 0


def _sampson(C, pts):
    hom = np.c_[pts, np.ones(len(pts))]
    Cx = hom @ C
    num = np.einsum('ij,ij->i', hom, Cx)
    den = 4 * (Cx[:, 0] ** 2 + Cx[:, 1] ** 2) + 1e-12
    return np.abs(num) / np.sqrt(den) * 2          # ~ geometric distance [px]


def _local_edges(img_bgr, roi, q: B1bParams):
    x0, y0, x1, y1 = roi
    crop = img_bgr[y0:y1, x0:x1]
    lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB)
    L = cv2.createCLAHE(clipLimit=q.clahe_clip, tileGridSize=(4, 4)).apply(lab[..., 0])
    chans = [L, lab[..., 1], lab[..., 2]]
    edges = np.zeros(L.shape, np.uint8)
    gxs, gys, mags = [], [], []
    for ch in chans:
        c = cv2.GaussianBlur(ch, (0, 0), 1.0)
        gx, gy = cv2.Sobel(c, cv2.CV_32F, 1, 0), cv2.Sobel(c, cv2.CV_32F, 0, 1)
        mag = cv2.magnitude(gx, gy)
        hi = max(float(np.percentile(mag, q.canny_hi_pct)), 8.0)
        edges |= cv2.Canny(c, q.canny_lo_ratio * hi, hi, L2gradient=True)
        gxs.append(gx), gys.append(gy), mags.append(mag)
    k = np.argmax(np.stack(mags), axis=0)                  # channel with the strongest gradient per pixel
    gx = np.take_along_axis(np.stack(gxs), k[None], 0)[0]
    gy = np.take_along_axis(np.stack(gys), k[None], 0)[0]
    return edges, gx, gy


def _seeds(ed, b1a: B1Result, shape, p: B1Params, q: B1bParams):
    """[(ellipse, kind)] with kind 'silhouette' (EDCircles leftovers) or 'arc' (curved-segment fits)."""
    seeds = [(c.ellipse, 'silhouette') for c in b1a.candidates if c is not b1a.selected]
    segs = ed.getSegments() or []
    lo, hi = _size_range(p, shape, None)
    for s in segs:
        s = np.asarray(s, np.float32).reshape(-1, 2)
        if len(s) < q.seed_min_arc_px:
            continue
        try:
            e = E.from_rotated_rect(cv2.fitEllipseDirect(s))
        except (cv2.error, ValueError):
            continue
        if not (lo <= e[2] <= hi * 1.3) or e[3] / e[2] < p.ratio_low:
            continue
        if np.sqrt(np.mean(_sampson(E.conic(e), s.astype(float)) ** 2)) > q.seed_fit_rms_px:
            continue
        seeds.append((e, 'arc'))
    out = []                                                # dedupe, largest first
    for e, kind in sorted(seeds, key=lambda t: -t[0][2] * t[0][3]):
        if all(E.iou(e, o[0]) < 0.8 for o in out):
            out.append((e, kind))
    return out[: q.max_seeds]


def _extent(e, d):
    """Half-extent of ellipse e along the unit direction d (support function)."""
    m = np.array([math.cos(e[4]), math.sin(e[4])])
    n = np.array([-m[1], m[0]])
    return math.sqrt((e[2] * (d @ m)) ** 2 + (e[3] * (d @ n)) ** 2)


def cylinder_consistent(rim, sil, q: B1bParams, near_circular: float = 0.9) -> bool:
    """Is `sil` plausibly the silhouette of a short cylinder whose top rim is `rim`? (approximate, with tolerances)

    Compared along the RIM's own directions (u = major, v = minor), because a strongly tilted cap's silhouette can be
    longer along the cylinder axis than across it (its fitted major axis then points along v):
      width:   silhouette half-extent along u ~ rim a (side lines tangent at the rim's major-axis ends)
      length:  silhouette half-extent along v >= rim b x (1 + cyl_min_extra) (the side wall adds length)
      lateral: centre offset along u small (the silhouette is swept along v, the projected axis)
    For a near-circular rim (top view) the length test is skipped (no visible side)."""
    a, b, t = rim[2], rim[3], rim[4]
    u = np.array([math.cos(t), math.sin(t)])
    v = np.array([-u[1], u[0]])
    if abs(_extent(sil, u) - a) > q.cyl_width_tol * a:
        return False
    if b / a < near_circular and _extent(sil, v) < b * (1 + q.cyl_min_extra):
        return False
    if abs((np.asarray(sil[:2]) - rim[:2]) @ u) > q.cyl_lateral_tol * a:
        return False
    return True


def _shared_fraction(rim, seed, tol):
    """Share of the rim perimeter lying within tol px of the seed boundary."""
    return float(np.mean(E.distance(seed, E.sample(rim, 120)) <= tol))


def _recover_in_seed(img, seed, kind, silhouettes, p: B1Params, q: B1bParams, rng):
    h, w = img.shape[:2]
    pts_seed = E.sample(seed, 72)
    cx, cy = seed[:2]
    half = q.roi_scale * np.abs(pts_seed - [cx, cy]).max(0)
    x0, y0 = int(max(0, cx - half[0])), int(max(0, cy - half[1]))
    x1, y1 = int(min(w, cx + half[0] + 1)), int(min(h, cy + half[1] + 1))
    if x1 - x0 < 10 or y1 - y0 < 10:
        return None
    edges, gx, gy = _local_edges(img, (x0, y0, x1, y1), q)
    infl = np.array([seed[0] - x0, seed[1] - y0, seed[2] * q.seed_inflate, seed[3] * q.seed_inflate, seed[4]])
    inside = E.mask(infl, edges.shape)
    ys, xs = np.nonzero(edges & (inside.astype(np.uint8) * 255))
    if len(xs) < 20:
        return None
    pts = np.c_[xs, ys].astype(float)
    g = np.c_[gx[ys, xs], gy[ys, xs]]
    g /= np.linalg.norm(g, axis=1, keepdims=True) + 1e-12
    seed_l = np.array([seed[0] - x0, seed[1] - y0, seed[2], seed[3], seed[4]])
    seed_area = seed[2] * seed[3]
    lo, hi = _size_range(p, img.shape, None)
    hyps = []
    for _ in range(q.ransac_iters):
        sub = pts[rng.choice(len(pts), 5, replace=False)]
        try:
            e = E.from_rotated_rect(cv2.fitEllipseDirect(sub.astype(np.float32)))
        except (cv2.error, ValueError):
            continue
        ar = e[2] * e[3] / seed_area
        rng_ar = q.area_ratio if kind == 'silhouette' else q.arc_area_ratio
        if not (rng_ar[0] <= ar <= rng_ar[1]) or not (lo <= e[2] <= hi):
            continue
        if kind == 'silhouette' and e[3] / e[2] > seed[3] / seed[2] + 0.05:
            continue
        C = E.conic(e)
        d = _sampson(C, pts)
        hom = np.c_[pts, np.ones(len(pts))]
        nrm = (hom @ C)[:, :2]
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        inl = (d <= q.inlier_px) & (np.abs((g * nrm).sum(1)) >= q.grad_cos)
        if inl.sum() < 12:
            continue
        # refit on inliers twice
        for _ in range(2):
            try:
                e = E.from_rotated_rect(cv2.fitEllipseDirect(pts[inl].astype(np.float32)))
            except (cv2.error, ValueError):
                break
            C = E.conic(e)
            d = _sampson(C, pts)
            nrm = (hom @ C)[:, :2]
            nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
            inl = (d <= q.inlier_px) & (np.abs((g * nrm).sum(1)) >= q.grad_cos)
            if inl.sum() < 12:
                break
        if inl.sum() < 12:
            continue
        hyps.append((int(inl.sum()), e, inl))
    if not hyps:
        return None
    # verify the best hypotheses (support/coverage on the local edge map, rms, not the seed)
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    ver = []
    seen = []
    for n_in, e, inl in sorted(hyps, key=lambda t: -t[0])[:12]:
        if any(E.iou(e, s) > 0.9 for s in seen):
            continue
        seen.append(e)
        sup, cov = _edge_score(e, dist, gx, gy, p)
        rms = float(np.sqrt(np.mean(_sampson(E.conic(e), pts[inl]) ** 2)))
        off = np.array([x0, y0, 0, 0, 0], float)
        iou_sil = max([E.iou(e + off, sl) for sl in silhouettes], default=0.0)
        shared = _shared_fraction(e, seed_l, q.shared_tol_px) if kind == 'silhouette' else None
        cyl = any(cylinder_consistent(e + off, sl, q, p.near_circular) for sl in silhouettes)
        ok = (sup >= q.min_support and cov >= q.min_coverage and rms <= q.max_rms_px and iou_sil < q.max_iou_with_seed
              and (shared is None or q.shared_arc[0] <= shared <= q.shared_arc[1]) and cyl)
        ver.append(dict(e=e, sup=sup, cov=cov, rms=rms, iou_seed=iou_sil, shared=shared, ok=ok, n=n_in, pts=pts[inl], kind=kind))
    good = sorted([v for v in ver if v['ok']], key=lambda v: -(v['sup'] * v['cov']))
    if not good:
        return dict(reason='verification', best=max(ver, key=lambda v: v['sup'] * v['cov']) if ver else None)
    best = good[0]
    rivals = [v for v in good[1:] if E.iou(v['e'], best['e']) < 0.7 and v['sup'] * v['cov'] >= q.ambiguity_ratio * best['sup'] * best['cov']]
    if rivals:
        return dict(reason='ambiguous', best=best)
    off = np.array([x0, y0, 0, 0, 0], float)
    best['e_img'] = best['e'] + off
    best['pts_img'] = best['pts'] + [x0, y0]
    best['reason'] = ''
    return best


def detect_rim_b1b(image_bgr: np.ndarray, p: B1Params, q: Optional[B1bParams] = None, fx: Optional[float] = None,
                   stamp=None, frame_id: str = ''):
    """B1b = B1a, plus weak-rim recovery inside geometric cap-silhouette seeds when B1a accepts nothing.
    Returns (B1Result, info) where info['stage'] is 'b1a' | 'recovered' | 'none' and info['reason'] explains."""
    q = q or B1bParams()
    t0 = time.perf_counter()
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr
    r = detect_rim_b1a(image_bgr, p, fx=fx, stamp=stamp, frame_id=frame_id)
    info = dict(stage='b1a', reason=r.reason, n_seeds=0, recovered=[])
    if r.selected is not None:
        r.frame.processing_time_s = time.perf_counter() - t0
        r.frame.method = 'classical_geom_B1b'
        return r, info
    ed = edge_drawing(gray, p.geom)
    seeds = _seeds(ed, r, gray.shape, p, q)
    silhouettes = [e for e, k in seeds if k == 'silhouette']
    info['n_seeds'] = len(seeds)
    rng = np.random.default_rng(q.rng_seed)
    edges = r.edges
    lines = ed.detectLines()
    lines = None if lines is None else lines.reshape(-1, 4)
    lo, hi = _size_range(p, gray.shape, fx)
    others = [c.ellipse for c in r.candidates]
    accepted = []
    for s, kind in seeds:
        rec = _recover_in_seed(image_bgr, s, kind, silhouettes, p, q, rng)
        if rec is None or rec.get('reason'):
            info['recovered'].append(dict(seed=s, kind=kind, reason='none' if rec is None else rec['reason']))
            continue
        e = rec['e_img']
        s_lines, bax = _lines_score(e, lines, p)
        sc = dict(edge=rec['sup'], coverage=rec['cov'], size=_size_score(e[2], lo, hi, p.size_ramp),
                  shape=_ramp(e[3] / e[2], p.ratio_low, p.ratio_ok), interior=_interior_score(e, edges, p),
                  nest=_nest_score(e, [o for o in others if E.iou(o, e) < 0.8], p), lines=s_lines)
        total = sum(p.weights.get(k, 0.0) * v for k, v in sc.items()) / sum(p.weights.values())
        cand = ScoredCandidate(e, sc, float(total), True, '', bax)
        info['recovered'].append(dict(seed=s, kind=kind, reason='', total=total, rms=rec['rms'], iou_seed=rec['iou_seed'],
                                      shared=rec['shared']))
        r.candidates.append(cand)
        if total >= p.min_score:
            accepted.append((cand, rec))
    # selection among recovered rims: best total; ambiguity between distinct objects -> reject
    best = None
    if accepted:
        accepted.sort(key=lambda t: -t[0].total)
        rivals = [a for a in accepted[1:] if E.iou(a[0].ellipse, accepted[0][0].ellipse) < 0.5
                  and a[0].total >= accepted[0][0].total - p.ambiguity_margin]
        if rivals:
            info.update(stage='none', reason='ambiguous_recovery')
        else:
            best = accepted[0]
    if best is None:
        if info['stage'] != 'none':
            info.update(stage='none', reason='no_recovery' if seeds else 'no_seeds')
        r.reason = info['reason']
        r.frame.processing_time_s = time.perf_counter() - t0
        r.frame.method = 'classical_geom_B1b'
        return r, info
    cand, rec = best
    r.selected, r.reason = cand, ''
    det = Detection(method='classical', label='cap', score=cand.total, rim_ellipse=cand.ellipse, rim_points=rec['pts_img'],
                    rim_score=cand.total, rim_valid=True, bottle_axis=cand.bottle_axis)
    h, w = gray.shape[:2]
    r.frame = DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h), method='classical_geom_B1b',
                             detections=[det], processing_time_s=time.perf_counter() - t0,
                             rejected_candidates=len(r.candidates) - 1)
    info.update(stage='recovered', reason='')
    return r, info
