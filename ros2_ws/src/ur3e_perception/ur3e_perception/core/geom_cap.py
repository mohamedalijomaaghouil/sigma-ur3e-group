"""Geometric cap-rim baselines (method B family), colour-independent: no HSV thresholds (pure, no ROS).

Every method returns ALL its ellipse candidates (for candidate-recall evaluation) and at most ONE selected rim,
reported in the rim fields of `Detection` (region fields stay None: these are rim-only detectors).

| Variant | Candidate generation                          | Selection (deliberately naive, no bottle context)   |
| ------- | --------------------------------------------- | --------------------------------------------------- |
| B0      | Canny (auto thresholds) -> contours -> direct  | highest edge support; accepted if support >= min    |
|         | least-squares ellipse fit (fitEllipseDirect)   |                                                     |
| R1      | Hough circles (HOUGH_GRADIENT_ALT)             | strongest circle (OpenCV order)                     |
| R2      | EDCircles (OpenCV contrib EdgeDrawing)         | largest ellipse inside the size limits              |

B1 (EDCircles candidates + verification + bottle context + refinement) is NOT implemented here yet.
Parameters are generic (unknown-bottle mode): pixel size limits only, no object dimensions.
"""
from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import List, Optional

import cv2
import numpy as np
import yaml

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.detection import Detection, DetectionFrame


@dataclass
class GeomParams:
    profile: str = 'generic_unknown_bottle'
    blur_sigma: float = 1.0
    canny_hi_percentile: float = 90.0      # Canny high threshold = this percentile of the Sobel magnitude
    canny_lo_ratio: float = 0.4
    canny_hi_median_k: float = 4.0         # ... but at least k x median gradient (noise-robust floor; 0 = off)
    min_semi_axis_px: float = 6.0
    max_semi_axis_frac: float = 0.45       # of min(image width, height)
    min_axis_ratio: float = 0.2            # b / a
    min_contour_points: int = 20           # B0
    support_tol_px: float = 1.5
    min_support: float = 0.5               # B0 acceptance; reported for all methods
    dedupe_iou: float = 0.9
    hough_dp: float = 1.5                  # R1
    hough_param1: float = 300.0
    hough_param2: float = 0.8
    hough_min_dist_px: float = 10.0
    ed_min_path_length: int = 30           # R2 (EdgeDrawing.Params.MinPathLength)
    ed_gradient_threshold: int = 20        # R2 (EdgeDrawing.Params.GradientThresholdValue)
    ed_parameter_free: bool = True         # R2: EDPF (parameter-free, noise-robust edge validation)

    def validate(self) -> 'GeomParams':
        if not (0 < self.canny_hi_percentile < 100 and 0 < self.canny_lo_ratio < 1):
            raise ValueError('canny_hi_percentile in (0, 100), canny_lo_ratio in (0, 1)')
        if not (0 < self.min_axis_ratio <= 1 and 0 <= self.min_support <= 1 and 0 < self.dedupe_iou <= 1):
            raise ValueError('min_axis_ratio in (0, 1], min_support and dedupe_iou in [0, 1]')
        return self


def save_geom_params(p: GeomParams, path, meta: Optional[dict] = None) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {'geom_cap': asdict(p.validate())}
    if meta:
        doc['meta'] = meta
    path.write_text(yaml.safe_dump(doc, sort_keys=False))
    return path


def load_geom_params(path=None) -> GeomParams:
    if not path:
        return GeomParams().validate()
    doc = yaml.safe_load(Path(path).read_text()) or {}
    raw = doc.get('geom_cap', {})
    unknown = set(raw) - {f.name for f in fields(GeomParams)}
    if unknown:
        raise ValueError(f'unknown geometric parameters: {sorted(unknown)}')
    return GeomParams(**raw).validate()


@dataclass
class RimCandidate:
    ellipse: np.ndarray            # (5,) convention of core/ellipse.py
    source: str                    # 'B0' | 'R1' | 'R2'
    support: float                 # share of the perimeter with an edge within support_tol_px
    max_gap_rad: float
    residual_px: Optional[float] = None
    vote: Optional[float] = None   # detector-specific strength (Hough quality, ...)


@dataclass
class GeomResult:
    frame: DetectionFrame
    candidates: List[RimCandidate]
    selected: Optional[RimCandidate]
    edges: np.ndarray = field(repr=False)


def edge_map(gray: np.ndarray, p: GeomParams) -> np.ndarray:
    g = cv2.GaussianBlur(gray, (0, 0), p.blur_sigma) if p.blur_sigma > 0 else gray
    mag = cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
    hi = max(float(np.percentile(mag, p.canny_hi_percentile)), p.canny_hi_median_k * float(np.median(mag)), 1.0)
    return cv2.Canny(g, p.canny_lo_ratio * hi, hi, L2gradient=True)


def _size_ok(e, shape, p: GeomParams) -> bool:
    lim = p.max_semi_axis_frac * min(shape[:2])
    return p.min_semi_axis_px <= e[3] and e[2] <= lim and e[3] / e[2] >= p.min_axis_ratio


def _similar(e1, e2, tol: float) -> bool:
    """Cheap duplicate test: centres within tol x a, axes within tol (relative)."""
    return (np.hypot(e1[0] - e2[0], e1[1] - e2[1]) <= tol * e2[2] and abs(e1[2] - e2[2]) <= tol * e2[2]
            and abs(e1[3] - e2[3]) <= tol * e2[3])


def _dedupe(cands: List[RimCandidate], thr: float) -> List[RimCandidate]:
    """Keep the best-supported of near-identical candidates (tolerance = 1 - dedupe_iou)."""
    out: List[RimCandidate] = []
    for c in sorted(cands, key=lambda k: -k.support):
        if not any(_similar(c.ellipse, o.ellipse, 1.0 - thr) for o in out):
            out.append(c)
    return out


def _with_support(e, src, dist, p, **kw) -> RimCandidate:
    sup, gap = E.edge_support(e, dist, p.support_tol_px)
    return RimCandidate(ellipse=e, source=src, support=sup, max_gap_rad=gap, **kw)


def _candidates_b0(gray, edges, dist, p):
    cs, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    out = []
    for c in cs:
        if len(c) < p.min_contour_points:
            continue
        try:
            e = E.from_rotated_rect(cv2.fitEllipseDirect(c.astype(np.float32)))
        except (cv2.error, ValueError):
            continue
        if not _size_ok(e, gray.shape, p):
            continue
        res = float(np.mean(E.distance(e, c.reshape(-1, 2)[:: max(1, len(c) // 120)])))
        out.append(_with_support(e, 'B0', dist, p, residual_px=res))
    return _dedupe(out, p.dedupe_iou)


def _candidates_r1(gray, edges, dist, p):
    g = cv2.GaussianBlur(gray, (0, 0), p.blur_sigma) if p.blur_sigma > 0 else gray
    rmax = int(p.max_semi_axis_frac * min(gray.shape[:2]))
    circles = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT_ALT, p.hough_dp, p.hough_min_dist_px, param1=p.hough_param1,
                               param2=p.hough_param2, minRadius=int(p.min_semi_axis_px), maxRadius=rmax)
    out = []
    if circles is not None:
        for rank, (x, y, r) in enumerate(circles.reshape(-1, 3)):
            e = E.normalize(x, y, r, r, 0.0)
            out.append(_with_support(e, 'R1', dist, p, vote=float(-rank)))   # OpenCV order = strength
    return out


def edge_drawing(gray, p: GeomParams):
    """EdgeDrawing instance with its edges detected (R2 settings); reuse it for ellipses AND lines."""
    ed = cv2.ximgproc.createEdgeDrawing()
    prm = cv2.ximgproc_EdgeDrawing_Params()
    prm.MinPathLength = int(p.ed_min_path_length)
    prm.GradientThresholdValue = int(p.ed_gradient_threshold)
    prm.PFmode = bool(p.ed_parameter_free)
    ed.setParams(prm)
    ed.detectEdges(gray)
    return ed


def _candidates_r2(gray, edges, dist, p, ed=None):
    ed = ed if ed is not None else edge_drawing(gray, p)
    rows = ed.detectEllipses()
    out = []
    if rows is not None:
        for row in rows.reshape(-1, 6):
            try:
                e = E.from_edcircles(row)
            except ValueError:
                continue
            if _size_ok(e, gray.shape, p):
                out.append(_with_support(e, 'R2', dist, p))
    return out


def _select(method: str, cands: List[RimCandidate], p: GeomParams) -> Optional[RimCandidate]:
    if not cands:
        return None
    if method == 'B0':
        best = max(cands, key=lambda k: (k.support, -(k.residual_px or 0)))
        return best if best.support >= p.min_support else None
    if method == 'R1':
        return max(cands, key=lambda k: k.vote)
    if method == 'R2':
        return max(cands, key=lambda k: k.ellipse[2] * k.ellipse[3])
    raise ValueError(method)


GENERATORS = {'B0': _candidates_b0, 'R1': _candidates_r1, 'R2': _candidates_r2}


def detect_rim(image_bgr: np.ndarray, method: str, p: GeomParams, stamp=None, frame_id: str = '') -> GeomResult:
    t0 = time.perf_counter()
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY) if image_bgr.ndim == 3 else image_bgr
    edges = edge_map(gray, p)
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    cands = GENERATORS[method](gray, edges, dist, p)
    sel = _select(method, cands, p)
    dets = []
    if sel is not None:
        band = np.zeros_like(edges)                       # measured rim points: edge pixels in a band around the rim
        cv2.polylines(band, [np.round(E.sample(sel.ellipse) * 16).astype(np.int32)], True, 255,
                      thickness=max(1, int(round(2 * p.support_tol_px))), lineType=cv2.LINE_8, shift=4)
        ys, xs = np.nonzero(band & edges)
        near = np.c_[xs, ys].astype(float)
        dets.append(Detection(method='classical', label='cap', score=float(np.clip(sel.support, 0, 1)),
                              rim_ellipse=sel.ellipse, rim_points=near if len(near) else None,
                              rim_score=float(np.clip(sel.support, 0, 1)), rim_valid=sel.support >= p.min_support))
    h, w = gray.shape[:2]
    frame = DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h), method=f'classical_geom_{method}',
                           detections=dets, processing_time_s=time.perf_counter() - t0,
                           rejected_candidates=max(0, len(cands) - len(dets)))
    return GeomResult(frame=frame, candidates=cands, selected=sel, edges=edges)
