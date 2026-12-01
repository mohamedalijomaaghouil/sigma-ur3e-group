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
