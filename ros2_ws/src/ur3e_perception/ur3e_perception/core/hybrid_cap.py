"""C0: hybrid colour-geometry cap detector (pure, no ROS).

Principle: HSV gives accurate cap REGIONS (method A); geometry decides WHICH same-coloured region is a bottle cap.
  C0a = A0 (colour blob) + geometric verification;  C0b = A2 (highlight-recovered region) + geometric verification.

1. Colour candidates: all A candidates whose AREA is plausible (shape-rejected candidates are kept: geometry judges
   them); both the colour-only and the recovered region are kept per candidate.
2. Per candidate, colour-independent geometric evidence (intensity edges, EDCircles ellipses, EdgeDrawing lines) in an
   expanded ROI that includes the neck and body:
     rim     an EDCircles ellipse associated with the region (centre inside, area 0.3-1.3x the region), scored by
             gradient-consistent edge support and coverage (B1a's edge score)
     shape   ellipse-likeness of the region outline x aspect plausibility (a rounded rectangle fits worse)
     nest    larger roughly concentric ellipses (neck / shoulder), B1a's nest score
     bottle  the bottle is WIDER than the candidate: long lines along the candidate's axis on both sides at
             1.3-4.5x its half-width (a cap is much narrower than the body; a bottle BASE is as wide as the body)
     cyl     an associated rim lies inside the region like the top of a short cylinder (B1b's extent test);
             0.5 for near-circular regions (top view: region ~ top face, no side visible)
3. Localisation decision: accept the best candidate only with >= min_evidence independent geometric cues among
   {rim, nest, bottle, cyl} and total >= min_score, and no distinct region within ambiguity_margin.
4. Rim (separate validity) for the selected cap: candidates = associated EDCircles ellipses, an ellipse fitted to the
   MEASURED edge points along the region boundary, and B1b recovery inside the region silhouette. Each is verified
   (edge support, coverage, residual, not the silhouette when tilted, cylinder consistency, and TOP-vs-BOTTOM: in a
   tilted view the top rim is offset from the silhouette centre AWAY from the bottle body, the cap's bottom edge
   TOWARDS it; the body direction comes from the bottle lines, and if it is unknown a tilted rim is not reported);
   rim_valid only if one passes. The localisation does not depend on it.
Output: Detection with region fields (center = region centroid, mask, contour, bbox, area, score = localisation
score) AND rim fields (rim_ellipse / rim_points / rim_score / rim_valid; None/False when no reliable rim).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import cv2
import numpy as np

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.detection import Detection, DetectionFrame
from ur3e_perception.core.geom_cap import _candidates_r2, edge_drawing, edge_map
from ur3e_perception.core.hsv_cap import HsvCapParams, detect_caps
from ur3e_perception.core.rim_b1 import (B1bParams, B1Params, _edge_score, _nest_score, _recover_in_seed,
                                         cylinder_consistent)

C0_SCORES = ('rim', 'shape', 'nest', 'bottle', 'cyl')


@dataclass
class C0Params:
    weights: Dict[str, float] = field(default_factory=lambda: dict(rim=0.30, shape=0.15, nest=0.20, bottle=0.20, cyl=0.15))
    min_evidence: int = 1            # independent geometric cues required among rim / nest / bottle / cyl
    min_score: float = 0.45
    ambiguity_margin: float = 0.05
    ev_rim: float = 0.6              # cue present if rim score >= this
    ev_nest: float = 0.4
    ev_bottle: float = 0.6
    shape_resid: float = 0.08        # mean outline-to-ellipse distance / a giving shape score 0
    aspect_ok: float = 2.2           # region aspect (a/b) up to which the aspect term is 1 ...
    aspect_max: float = 3.2          # ... and 0 from here
    bottle_dist: tuple = (1.3, 4.5)  # line distance from the centre, x region half-width across the axis
    line_min_len: float = 1.0        # x region semi-major axis
    line_angle_deg: float = 20.0
    near_circular: float = 0.85      # region b/a above which the axis is undefined (top view)
    rim_area: tuple = (0.3, 1.3)     # associated ellipse area / region area
    rim_min_support: float = 0.5     # rim verification
    rim_min_coverage: float = 0.6
    rim_max_rms_px: float = 1.5
    b1: B1Params = field(default_factory=B1Params)
    b1b: B1bParams = field(default_factory=B1bParams)


@dataclass
class C0Candidate:
    region: np.ndarray               # bool mask used for localisation (variant's region)
    colour_region: np.ndarray        # bool mask before recovery
    contour: np.ndarray
    centroid: np.ndarray
    bbox: np.ndarray
    area: float
    region_ellipse: Optional[np.ndarray]
    scores: Dict[str, float]
    evidence: List[str]
    total: float
    a_reject_reason: str             # method-A verdict on this candidate ('' = A accepted it)
    rim_ellipses: List[np.ndarray] = field(default_factory=list)


@dataclass
class C0Result:
    frame: DetectionFrame
    candidates: List[C0Candidate]
    selected: Optional[C0Candidate]
    reason: str                      # localisation: '' accepted | no_colour_candidates | no_evidence | low_score | ambiguous
    rim_reason: str                  # rim: '' valid | not_attempted | no_verified_rim
    rim_source: str = ''             # edcircles | region_edges | recovery


def _region_axes(e):
    u = np.array([math.cos(e[4]), math.sin(e[4])])
    return u, np.array([-u[1], u[0]])


def _bottle_score(e, lines, q: C0Params, return_dir: bool = False):
    """Lines along the axis (region minor-axis direction) on both sides, farther than the region's half-width.
    With return_dir: (score, unit direction along the axis towards the bottle body or None)."""
    if e is None or e[3] / e[2] >= q.near_circular or lines is None or not len(lines):
        return (0.0, None) if return_dir else 0.0
    u, v = _region_axes(e)                       # u = region major (across the axis), v = axis
    sides, along = set(), []
    for x1, y1, x2, y2 in lines:
        d = np.array([x2 - x1, y2 - y1], float)
        L = np.linalg.norm(d)
        if L < q.line_min_len * e[2] or abs(d @ v) / L < math.cos(math.radians(q.line_angle_deg)):
            continue
        mid = np.array([(x1 + x2) / 2 - e[0], (y1 + y2) / 2 - e[1]])
        off = mid @ u                             # perpendicular distance across the axis
        if q.bottle_dist[0] * e[2] <= abs(off) <= q.bottle_dist[1] * e[2]:
            sides.add(np.sign(off))
            along.append(mid @ v)                 # where the body lines lie along the axis
    score = {0: 0.0, 1: 0.6}.get(len(sides), 1.0)
    if not return_dir:
        return score
    body = None
    if along and abs(np.mean(np.sign(along))) >= 0.5:
        body = v * np.sign(np.mean(along))
    return score, body


def _shape_score(contour, e, q: C0Params):
    if e is None or len(contour) < 8:
        return 0.0
    res = float(np.mean(E.distance(e, contour[:: max(1, len(contour) // 120)])))
    ell = float(np.clip(1.0 - res / (q.shape_resid * e[2]), 0.0, 1.0))
    aspect = e[2] / e[3]
    asp = 1.0 if aspect <= q.aspect_ok else float(np.clip((q.aspect_max - aspect) / (q.aspect_max - q.aspect_ok), 0, 1))
    return ell * asp


def detect_cap_c0(image_bgr: np.ndarray, hsv: HsvCapParams, q: Optional[C0Params] = None, stamp=None,
                  frame_id: str = '', variant: str = 'C0b') -> C0Result:
    q = q or C0Params()
    t0 = time.perf_counter()
    a = detect_caps(image_bgr, hsv)                      # colour candidates (A0 or A2 per hsv.recovery)
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    p = q.b1
    edges = edge_map(gray, p.geom)
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    g = cv2.GaussianBlur(gray, (0, 0), p.geom.blur_sigma) if p.geom.blur_sigma > 0 else gray
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    ed = edge_drawing(gray, p.geom)
    ells = [c.ellipse for c in _candidates_r2(gray, edges, dist, p.geom, ed=ed)]
    lines = ed.detectLines()
    lines = None if lines is None else lines.reshape(-1, 4)
    cands: List[C0Candidate] = []
    for k in a.candidates:
        if k.reject_reason in ('area<min', 'area>max'):
            continue
        region = k.region
        colour_region = region & (a.colour_mask > 0)
        cont = k.contour.astype(np.float32)
        try:
            e_r = E.from_rotated_rect(cv2.fitEllipseDirect(cont)) if len(cont) >= 5 else None
        except (cv2.error, ValueError):
            e_r = None
        # associated EDCircles rims
        assoc, rim_sc = [], 0.0
        for e in ells:
            cx, cy = int(round(e[0])), int(round(e[1]))
            if not (0 <= cy < region.shape[0] and 0 <= cx < region.shape[1]) or not region[cy, cx]:
                continue
            ratio = math.pi * e[2] * e[3] / max(1.0, k.area_px)
            if not (q.rim_area[0] <= ratio <= q.rim_area[1]):
                continue
            sup, cov = _edge_score(e, dist, gx, gy, p)
            assoc.append(e)
            rim_sc = max(rim_sc, 0.5 * sup + 0.5 * cov)
        near_circ = e_r is not None and e_r[3] / e_r[2] >= q.near_circular
        cyl = 0.5 if near_circ else (1.0 if (e_r is not None and any(cylinder_consistent(r, e_r, q.b1b, p.near_circular) for r in assoc)) else 0.0)
        sc = dict(rim=rim_sc, shape=_shape_score(k.contour.astype(float), e_r, q),
                  nest=_nest_score(e_r, [o for o in ells if E.iou(o, e_r) < 0.8], p) if e_r is not None else 0.0,
                  bottle=_bottle_score(e_r, lines, q), cyl=cyl)
        ev = [n for n, ok in (('rim', sc['rim'] >= q.ev_rim), ('nest', sc['nest'] >= q.ev_nest),
                              ('bottle', sc['bottle'] >= q.ev_bottle), ('cyl', sc['cyl'] >= 1.0)) if ok]
        total = sum(q.weights.get(n, 0) * v for n, v in sc.items()) / sum(q.weights.values())
        cands.append(C0Candidate(region=region, colour_region=colour_region, contour=k.contour, centroid=k.centroid,
                                 bbox=k.bbox, area=k.area_px, region_ellipse=e_r, scores=sc, evidence=ev,
                                 total=float(total), a_reject_reason=k.reject_reason, rim_ellipses=assoc))
    sel, why = None, ''
    ok = sorted([c for c in cands if len(c.evidence) >= q.min_evidence], key=lambda c: -c.total)
    if not cands:
        why = 'no_colour_candidates'
    elif not ok:
        why = 'no_evidence'
    elif ok[0].total < q.min_score:
        why = 'low_score'
    elif any(c.total >= ok[0].total - q.ambiguity_margin and not (c.region & ok[0].region).any() for c in ok[1:]):
        why = 'ambiguous'
    else:
        sel = ok[0]
    # rim extraction for the selected cap (separate validity)
    rim, rim_pts, rim_score, rim_reason, rim_src = None, None, None, 'not_attempted', ''
    if sel is not None:
        rim_reason = 'no_verified_rim'
        tilted = sel.region_ellipse is not None and sel.region_ellipse[3] / sel.region_ellipse[2] < q.near_circular
        body_dir = _bottle_score(sel.region_ellipse, lines, q, return_dir=True)[1] if tilted else None
        hyps = [(e, 'edcircles') for e in sel.rim_ellipses]
        # ellipse fitted to MEASURED edge points along the region boundary (top views: region outline ~ rim)
        band = np.zeros(edges.shape, np.uint8)
        cv2.drawContours(band, [sel.contour.reshape(-1, 1, 2).astype(np.int32)], -1, 255, thickness=5)
        ys, xs = np.nonzero(band & edges)
        if len(xs) >= 12:
            try:
                hyps.append((E.from_rotated_rect(cv2.fitEllipseDirect(np.c_[xs, ys].astype(np.float32))), 'region_edges'))
            except (cv2.error, ValueError):
                pass
        if tilted and sel.region_ellipse is not None:      # weak-rim recovery inside the colour silhouette
            rec = _recover_in_seed(image_bgr, sel.region_ellipse, 'silhouette', [sel.region_ellipse], p, q.b1b,
                                   np.random.default_rng(q.b1b.rng_seed))
            if rec is not None and not rec.get('reason'):
                hyps.append((rec['e_img'], 'recovery'))
        best = None
        for e, src in hyps:
            sup, cov = _edge_score(e, dist, gx, gy, p)
            if src == 'recovery':
                sup, cov = max(sup, q.rim_min_support), max(cov, q.rim_min_coverage)   # verified locally in recovery
            if sup < q.rim_min_support or cov < q.rim_min_coverage:
                continue
            if tilted and sel.region_ellipse is not None:
                if E.iou(e, sel.region_ellipse) >= q.b1b.max_iou_with_seed:          # never the whole silhouette
                    continue
                if not cylinder_consistent(e, sel.region_ellipse, q.b1b, p.near_circular):
                    continue
                if body_dir is None:                                                # top vs bottom undecidable
                    continue
                if (np.asarray(e[:2]) - sel.region_ellipse[:2]) @ body_dir >= 0:     # offset towards the body: bottom edge
                    continue
            near = np.zeros(edges.shape, np.uint8)
            cv2.polylines(near, [np.round(E.sample(e) * 16).astype(np.int32)], True, 255, 3, cv2.LINE_8, 4)
            yy, xx = np.nonzero(near & edges)
            if len(xx) < 10:
                continue
            pts = np.c_[xx, yy].astype(float)
            rms = float(np.sqrt(np.mean(E.distance(e, pts[:: max(1, len(pts) // 150)]) ** 2)))
            if rms > q.rim_max_rms_px:
                continue
            s = sup * cov
            if best is None or s > best[0]:
                best = (s, e, pts, src)
        if best is not None:
            rim, rim_pts, rim_score, rim_reason, rim_src = best[1], best[2], float(np.clip(best[0], 0, 1)), '', best[3]
    dets = []
    if sel is not None:
        dets.append(Detection(method='classical', label='cap', score=float(np.clip(sel.total, 0, 1)), bbox=sel.bbox,
                              center=sel.centroid, contour=sel.contour.astype(float), mask=sel.region, area_px=sel.area,
                              rim_ellipse=rim, rim_points=rim_pts, rim_score=rim_score, rim_valid=rim is not None))
    h, w = gray.shape[:2]
    frame = DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h), method=f'classical_hybrid_{variant}',
                           detections=dets, processing_time_s=time.perf_counter() - t0,
                           rejected_candidates=len(cands) - len(dets))
    return C0Result(frame=frame, candidates=cands, selected=sel, reason=why, rim_reason=rim_reason, rim_source=rim_src)
