"""Bottle-cap detection, classical method A: HSV colour segmentation (pure, unit-tested, no ROS).

Pipeline: BGR -> optional blur -> HSV -> colour mask (union of one or more HSV intervals of a colour PROFILE; hue may
wrap around 180) -> opening (speckle) then closing (holes) -> external contours = colour blobs -> REGION RECOVERY
(variant) -> candidates with geometric features -> filters -> score -> `Detection` (common interface,
`method='classical'`, `label='cap'`).

Variants (parameter `recovery`):
- A0 'none'      : region = colour blob.
- A1 'hull'      : region = convex hull of the colour blob (a cap top/silhouette is convex). Fills reflection notches,
                   but also any concavity, and makes the solidity filter meaningless (always 1).
- A2 'highlight' : region = colour blob + HIGHLIGHT pixels that lie inside the blob's convex hull. A highlight pixel
                   is bright (V >= hl_v_min) or washed-out (S <= hl_s_max): a specular reflection on the cap is white,
                   not cap-coloured, so no colour interval can keep it without also admitting white background. Only
                   pixels inside the hull are added, so white background elsewhere never enters. A region whose
                   recovered share exceeds max_recovered_frac is rejected ('recovery').
The colour mask (before recovery) and the recovered region are both kept (`CapResult`).

What the colour profile must separate (current bottle: opaque dark-blue cap on a transparent light-blue bottle):
the transparent body is lighter and shifted in hue; other objects of the same colour are only handled by the
geometric filters (the known limit of method A; methods B/C use geometry).

Method A fits NO ellipse. `center` is the centroid of the region (image moments): NOT the centre of the projected
circular top rim (the region is the visible silhouette, top + side). The rim is extracted later, inside the region.

No thresholds are hard-coded: profiles are tuned on the real D435 image (`hsv_tuner`) and stored as YAML.
OpenCV HSV ranges: H in [0, 179], S and V in [0, 255].
"""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from ur3e_perception.core.detection import Detection, DetectionFrame

RECOVERY_MODES = ('none', 'hull', 'highlight')          # A0, A1, A2
VARIANT_NAME = {'none': 'A0', 'hull': 'A1', 'highlight': 'A2'}


@dataclass
class HsvCapParams:
    profile: str = 'unnamed'
    # primary HSV interval (edited by the tuner trackbars). h_min > h_max = hue range wrapping around 180.
    h_min: int = 0
    h_max: int = 179
    s_min: int = 0
    s_max: int = 255
    v_min: int = 0
    v_max: int = 255
    # further intervals of the same profile (e.g. a two-tone cap): [h_min, h_max, s_min, s_max, v_min, v_max] each
    extra_intervals: List[List[int]] = field(default_factory=list)
    # pre-processing / morphology (kernel sizes in px, 0 = off; elliptical kernels)
    blur_ksize: int = 0
    open_ksize: int = 3
    open_iter: int = 1
    close_ksize: int = 5
    close_iter: int = 1
    # region recovery (A0 / A1 / A2)
    recovery: str = 'highlight'
    hl_v_min: int = 130                 # highlight: V >= hl_v_min ...
    hl_s_max: int = 70                  # ... or S <= hl_s_max (inside the blob's convex hull only)
    max_recovered_frac: float = 0.30    # region rejected if more than this share was added by recovery
    # candidate filters (computed on the final region)
    min_area_px: int = 150
    max_area_px: int = 120000
    min_solidity: float = 0.80          # area / convex hull area
    min_extent: float = 0.50            # area / bounding-box area
    max_aspect: float = 3.0             # long / short side of the min-area rectangle
    min_score: float = 0.5

    def intervals(self) -> List[Tuple[int, int, int, int, int, int]]:
        return [(self.h_min, self.h_max, self.s_min, self.s_max, self.v_min, self.v_max)] + \
               [tuple(int(v) for v in iv) for iv in self.extra_intervals]

    def validate(self) -> 'HsvCapParams':
        for k, iv in enumerate(self.intervals()):
            if len(iv) != 6:
                raise ValueError(f'interval {k} must have 6 values')
            h0, h1, s0, s1, v0, v1 = iv
            if not (0 <= h0 <= 179 and 0 <= h1 <= 179 and 0 <= s0 <= s1 <= 255 and 0 <= v0 <= v1 <= 255):
                raise ValueError(f'interval {k} out of range or min > max (S, V): {iv}')
        for name in ('blur_ksize', 'open_ksize', 'close_ksize', 'open_iter', 'close_iter', 'min_area_px'):
            if getattr(self, name) < 0:
                raise ValueError(f'{name} must be >= 0')
        if self.recovery not in RECOVERY_MODES:
            raise ValueError(f'recovery must be one of {RECOVERY_MODES}')
        if not (0 <= self.hl_v_min <= 255 and 0 <= self.hl_s_max <= 255 and 0 <= self.max_recovered_frac <= 1):
            raise ValueError('hl_v_min, hl_s_max in [0, 255]; max_recovered_frac in [0, 1]')
        if self.max_area_px < self.min_area_px:
            raise ValueError('max_area_px must be >= min_area_px')
        if not (0 <= self.min_solidity <= 1 and 0 <= self.min_extent <= 1 and 0 <= self.min_score <= 1):
            raise ValueError('min_solidity, min_extent and min_score must be in [0, 1]')
        if self.max_aspect < 1:
            raise ValueError('max_aspect must be >= 1')
        return self


def save_params(params: HsvCapParams, path, meta: Optional[dict] = None) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {'hsv_cap': asdict(params.validate())}
    if meta:
        doc['meta'] = meta
    path.write_text(yaml.safe_dump(doc, sort_keys=False))
    return path


def load_params(path, **overrides) -> HsvCapParams:
    doc = yaml.safe_load(Path(path).read_text()) or {}
    raw = dict(doc.get('hsv_cap', doc))
    raw.update(overrides)
    known = {f.name for f in fields(HsvCapParams)}
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f'unknown HSV parameters: {sorted(unknown)}')
    return HsvCapParams(**raw).validate()


def _odd(k: int) -> int:
    return k if k % 2 == 1 else k + 1


def colour_mask(hsv: np.ndarray, p: HsvCapParams) -> np.ndarray:
    """Union of the profile's HSV intervals (uint8 0/255), before morphology."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for h0, h1, s0, s1, v0, v1 in p.intervals():
        if h0 <= h1:
            mask |= cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1))
        else:                                               # hue wraps around 180
            mask |= cv2.inRange(hsv, (h0, s0, v0), (179, s1, v1)) | cv2.inRange(hsv, (0, s0, v0), (h1, s1, v1))
    return mask


def hsv_mask(image_bgr: np.ndarray, p: HsvCapParams) -> Tuple[np.ndarray, np.ndarray]:
    """(colour mask after morphology, uint8 0/255; hsv image)."""
    img = image_bgr
    if p.blur_ksize > 1:
        k = _odd(p.blur_ksize)
        img = cv2.GaussianBlur(img, (k, k), 0)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = colour_mask(hsv, p)
    if p.open_ksize > 1 and p.open_iter > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(p.open_ksize),) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=p.open_iter)
    if p.close_ksize > 1 and p.close_iter > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (_odd(p.close_ksize),) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=p.close_iter)
    return mask, hsv


def highlight_mask(hsv: np.ndarray, p: HsvCapParams) -> np.ndarray:
    return ((hsv[..., 2] >= p.hl_v_min) | (hsv[..., 1] <= p.hl_s_max)).astype(np.uint8) * 255


@dataclass
class Candidate:
    contour: np.ndarray            # (M, 2) int px, outline of the final region
    area_px: float                 # final region area (after recovery)
    colour_area_px: float          # area of the colour blob before recovery
    recovered_frac: float          # share of the final region added by recovery
    bbox: np.ndarray               # (4,) u_min, v_min, u_max, v_max
    centroid: np.ndarray           # (2,) region centroid (moments) -- NOT the top-rim centre
    solidity: float
    extent: float
    aspect: float
    score: float
    accepted: bool
    reject_reason: str             # '' when accepted
    region: Optional[np.ndarray] = None   # (H, W) bool final region


def score_candidate(solidity: float, extent: float, aspect: float, max_aspect: float) -> float:
    """Shape plausibility in [0, 1] for a compact convex blob (a cap seen from any side).

    0.5 x solidity + 0.3 x extent + 0.2 x aspect term (1 for a square box, 0 at max_aspect). Colour is not scored:
    it is already required by the mask.
    """
    aspect_term = 1.0 if max_aspect <= 1 else float(np.clip((max_aspect - aspect) / (max_aspect - 1.0), 0.0, 1.0))
    return float(np.clip(0.5 * solidity + 0.3 * extent + 0.2 * aspect_term, 0.0, 1.0))


def _features(region_u8: np.ndarray) -> Optional[tuple]:
    cs, _ = cv2.findContours(region_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    area = float(cv2.contourArea(c))
    x, y, w, h = cv2.boundingRect(c)
    hull_area = float(cv2.contourArea(cv2.convexHull(c)))
    solidity = area / hull_area if hull_area > 0 else 0.0
    extent = area / float(w * h) if w * h > 0 else 0.0
    (_, _), (rw, rh), _ = cv2.minAreaRect(c)
    aspect = max(rw, rh) / max(1e-6, min(rw, rh))
    m = cv2.moments(c)
    centroid = np.array([m['m10'] / m['m00'], m['m01'] / m['m00']]) if m['m00'] > 0 else np.array([x + w / 2, y + h / 2])
    return c, area, np.array([x, y, x + w - 1, y + h - 1], float), centroid, solidity, extent, aspect


def find_candidates(mask: np.ndarray, p: HsvCapParams, hsv: Optional[np.ndarray] = None) -> List[Candidate]:
    """Candidates from the colour mask, with the recovery variant applied per blob (hsv needed for A2)."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    hl = highlight_mask(hsv, p) if (p.recovery == 'highlight' and hsv is not None) else None
    out: List[Candidate] = []
    for c in contours:
        colour_area = float(cv2.contourArea(c))
        if colour_area < max(1.0, p.min_area_px * 0.25):    # ignore specks entirely
            continue
        blob = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(blob, [c], -1, 255, thickness=-1)
        blob &= mask                                          # the blob's own colour pixels (holes stay holes)
        region = blob
        if p.recovery in ('hull', 'highlight'):
            hull = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(hull, [cv2.convexHull(c)], -1, 255, thickness=-1)
            region = hull if p.recovery == 'hull' else (blob | (hull & hl if hl is not None else 0))
        f = _features(region)
        if f is None:
            continue
        cont, area, bbox, centroid, solidity, extent, aspect = f
        region_px = float((region > 0).sum())
        rec_frac = max(0.0, 1.0 - float((blob > 0).sum()) / region_px) if region_px > 0 else 0.0
        score = score_candidate(solidity, extent, aspect, p.max_aspect)
        reason = ''
        if area < p.min_area_px:
            reason = 'area<min'
        elif area > p.max_area_px:
            reason = 'area>max'
        elif p.recovery == 'highlight' and rec_frac > p.max_recovered_frac:
            reason = 'recovery'
        elif solidity < p.min_solidity:
            reason = 'solidity'
        elif extent < p.min_extent:
            reason = 'extent'
        elif aspect > p.max_aspect:
            reason = 'aspect'
        elif score < p.min_score:
            reason = 'score'
        out.append(Candidate(contour=cont.reshape(-1, 2), area_px=area, colour_area_px=colour_area,
                             recovered_frac=rec_frac, bbox=bbox, centroid=centroid, solidity=solidity, extent=extent,
                             aspect=aspect, score=score, accepted=not reason, reject_reason=reason, region=region > 0))
    out.sort(key=lambda k: (k.accepted, k.score, k.area_px), reverse=True)
    return out


@dataclass
class CapResult:
    frame: DetectionFrame          # accepted candidates as common-interface Detections
    colour_mask: np.ndarray        # uint8 0/255, after morphology, BEFORE recovery
    region_mask: np.ndarray        # uint8 0/255, union of all candidate regions AFTER recovery
    candidates: List[Candidate]    # all, incl. rejected (with reasons and metrics)

    @property
    def recovered_mask(self) -> np.ndarray:
        """Pixels added by recovery (in a region, not in the colour mask)."""
        return ((self.region_mask > 0) & (self.colour_mask == 0)).astype(np.uint8) * 255


def detect_caps(image_bgr: np.ndarray, p: HsvCapParams, stamp: Optional[float] = None, frame_id: str = '') -> CapResult:
    """Run method A (variant from p.recovery) on one image."""
    t0 = time.perf_counter()
    mask, hsv = hsv_mask(image_bgr, p)
    cands = find_candidates(mask, p, hsv)
    region_mask = np.zeros(mask.shape, np.uint8)
    dets = []
    for k in cands:
        region_mask[k.region] = 255
        if k.accepted:
            dets.append(Detection(method='classical', label='cap', score=k.score, bbox=k.bbox, center=k.centroid,
                                  contour=k.contour.astype(float), mask=k.region, area_px=k.area_px))
    h, w = image_bgr.shape[:2]
    frame = DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h),
                           method=f'classical_hsv_{VARIANT_NAME[p.recovery]}', detections=dets,
                           processing_time_s=time.perf_counter() - t0,
                           rejected_candidates=sum(not k.accepted for k in cands))
    return CapResult(frame=frame, colour_mask=mask, region_mask=region_mask, candidates=cands)


def suggest_range(hsv_samples: np.ndarray, margin: Tuple[int, int, int] = (8, 40, 40)) -> dict:
    """Threshold suggestion from HSV samples clicked on the target: 5th-95th percentile +- margin.

    Hue is handled on the circle (samples near 0/179 give a wrapping range). Returns h_min, h_max, s_min, s_max,
    v_min, v_max as ints. Only a starting point for manual tuning.
    """
    s = np.asarray(hsv_samples, float).reshape(-1, 3)
    if len(s) == 0:
        raise ValueError('no samples')
    h = s[:, 0]
    ang = h * (2 * np.pi / 180.0)
    mean_h = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180.0
    dh = (h - mean_h + 90.0) % 180.0 - 90.0                      # signed hue offsets on the circle
    h_lo = (mean_h + np.percentile(dh, 5) - margin[0]) % 180.0
    h_hi = (mean_h + np.percentile(dh, 95) + margin[0]) % 180.0
    out = dict(h_min=int(round(h_lo)) % 180, h_max=int(round(h_hi)) % 180)
    for name, col, m in (('s', 1, margin[1]), ('v', 2, margin[2])):
        out[f'{name}_min'] = int(np.clip(np.percentile(s[:, col], 5) - m, 0, 255))
        out[f'{name}_max'] = int(np.clip(np.percentile(s[:, col], 95) + m, 0, 255))
    return out
