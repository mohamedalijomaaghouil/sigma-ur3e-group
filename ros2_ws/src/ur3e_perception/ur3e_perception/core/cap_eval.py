"""Evaluation protocol shared by all cap detectors (A0/A1/A2 now; B, C later). Pure, no ROS.

A detector is a function `(image_bgr, params_file) -> MethodOutput` registered in METHODS. Every method returns the
common `DetectionFrame` plus optional method-specific metrics, so the same evaluation, tables and overlays work for
all of them.

Inputs (`load_images`):
- a D2 dataset folder (images/*.png + frames.csv, written by hsv_tuner recording or dataset_recorder), or
- a plain folder of PNG/JPG images (e.g. snapshots/*_raw.png).
Optional ground truth: `labels.yaml` in the input folder and/or an external labels file (`labels_file`, e.g. rim
annotations kept in git while raw data stays in data/), keyed by dataset folder name then image name:
    <image file name>: {cap: true|false, center: [u, v], mask: <png, white = cap region>,
                        rim_ellipse: [cx, cy, a, b, theta], rim_visibility: full|partial|unidentifiable, ...}
`cap: false` marks a negative image (no cap: any detection is a false positive). All other keys are optional.
Rim annotations with visibility 'unidentifiable', no rim_ellipse, or rim_qa != 'accepted' (annotation quality rule)
are excluded from rim metrics.

Rim metrics (methods that output Detection.rim_ellipse, i.e. the B family):
- candidate recall: the annotated rim is among the method's candidates (IoU >= RIM_MATCH_IOU);
- selection accuracy: the selected rim matches the annotation (IoU >= RIM_MATCH_IOU);
- accuracy of the selected rim: centre error, semi-axis errors, orientation error (undefined for nearly circular
  references), IoU.
A candidate-selection failure (rim among candidates, wrong one selected) is thus separated from an ellipse-detection
failure (rim not among candidates).

Per image and method: number of accepted detections, best score, region centroid, area, processing time, method
metrics; with ground truth: centroid error [px] and IoU with the labelled region.
"""
from __future__ import annotations

import csv
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

import cv2
import numpy as np
import yaml

from ur3e_perception.core.detection import DetectionFrame


@dataclass
class MethodOutput:
    frame: DetectionFrame
    metrics: Dict[str, float] = field(default_factory=dict)   # method-specific, best candidate (e.g. recovered_frac)
    overlay: Optional[np.ndarray] = None                       # optional method-specific visualisation (BGR)
    candidate_ellipses: Optional[List[np.ndarray]] = None      # all rim candidates (B family), for candidate recall


def _method_a(variant: str) -> Callable[[np.ndarray, str], MethodOutput]:
    def run(img: np.ndarray, params_file: str) -> MethodOutput:
        from ur3e_perception.core.hsv_cap import detect_caps, load_params
        r = detect_caps(img, load_params(params_file, recovery=variant))
        acc = [k for k in r.candidates if k.accepted]
        m = {}
        if acc:
            k = acc[0]
            m = dict(solidity=k.solidity, extent=k.extent, aspect=k.aspect, recovered_frac=k.recovered_frac,
                     colour_area_px=k.colour_area_px)
        vis = img.copy()
        vis[r.recovered_mask > 0] = (255, 0, 255)
        for k in r.candidates:
            cv2.drawContours(vis, [k.contour.reshape(-1, 1, 2)], -1, (0, 220, 0) if k.accepted else (0, 0, 255), 2)
            if k.accepted:
                cv2.drawMarker(vis, tuple(int(v) for v in k.centroid), (255, 255, 0), cv2.MARKER_CROSS, 14, 2)
        return MethodOutput(r.frame, m, vis)
    return run


def _method_b(variant: str) -> Callable[[np.ndarray, str], MethodOutput]:
    def run(img: np.ndarray, params_file: str) -> MethodOutput:
        from ur3e_perception.core import ellipse as E
        from ur3e_perception.core.geom_cap import detect_rim, load_geom_params
        r = detect_rim(img, variant, load_geom_params(params_file or None))
        vis = img.copy()
        for c in r.candidates:
            cv2.polylines(vis, [np.round(E.sample(c.ellipse) * 16).astype(np.int32)], True, (0, 220, 255), 1, cv2.LINE_AA, 4)
        m = {'n_candidates': float(len(r.candidates))}
        if r.selected is not None:
            cv2.polylines(vis, [np.round(E.sample(r.selected.ellipse) * 16).astype(np.int32)], True, (0, 220, 0), 2, cv2.LINE_AA, 4)
            m.update(support=r.selected.support, max_gap_deg=float(np.degrees(r.selected.max_gap_rad)))
        return MethodOutput(r.frame, m, vis, [c.ellipse for c in r.candidates])
    return run


def _method_b1a(img: np.ndarray, params_file: str) -> MethodOutput:
    from ur3e_perception.core import ellipse as E
    from ur3e_perception.core.rim_b1 import detect_rim_b1a, load_b1_params
    r = detect_rim_b1a(img, load_b1_params(params_file or None))
    vis = img.copy()
    for c in r.candidates:
        cv2.polylines(vis, [np.round(E.sample(c.ellipse) * 16).astype(np.int32)], True,
                      (0, 220, 255) if c.gates_ok else (150, 150, 150), 1, cv2.LINE_AA, 4)
    m = {'n_candidates': float(len(r.candidates)), 'reject_reason': r.reason or 'accepted'}
    if r.selected is not None:
        cv2.polylines(vis, [np.round(E.sample(r.selected.ellipse) * 16).astype(np.int32)], True, (0, 220, 0), 2, cv2.LINE_AA, 4)
        m.update(total=r.selected.total, **{f's_{k}': v for k, v in r.selected.scores.items()})
    cv2.putText(vis, f"B1a: {r.reason or 'accepted'}", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
    return MethodOutput(r.frame, m, vis, [c.ellipse for c in r.candidates])


METHODS: Dict[str, Callable[[np.ndarray, str], MethodOutput]] = {
    'A0': _method_a('none'), 'A1': _method_a('hull'), 'A2': _method_a('highlight'),
    'B0': _method_b('B0'), 'R1': _method_b('R1'), 'R2': _method_b('R2'), 'B1a': _method_b1a, 'B1b': None,
}


def _method_b1b(img: np.ndarray, params_file: str) -> MethodOutput:
    from ur3e_perception.core import ellipse as E
    from ur3e_perception.core.rim_b1 import detect_rim_b1b, load_b1_params
    r, info = detect_rim_b1b(img, load_b1_params(params_file or None))
    vis = img.copy()
    for x in info['recovered']:
        cv2.polylines(vis, [np.round(E.sample(x['seed']) * 16).astype(np.int32)], True, (255, 160, 0), 1, cv2.LINE_AA, 4)
    if r.selected is not None:
        cv2.polylines(vis, [np.round(E.sample(r.selected.ellipse) * 16).astype(np.int32)], True, (0, 220, 0), 2, cv2.LINE_AA, 4)
    tag = info['stage'] if r.selected is not None else (r.reason or 'none')
    cv2.putText(vis, f'B1b: {tag}', (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
    m = {'n_candidates': float(len(r.candidates)), 'reject_reason': 'accepted' if r.selected is not None else (r.reason or 'none'),
         'stage': info['stage'], 'n_seeds': float(info['n_seeds'])}
    return MethodOutput(r.frame, m, vis, [c.ellipse for c in r.candidates])


METHODS['B1b'] = _method_b1b


def _method_c0(variant: str) -> Callable[[np.ndarray, str], MethodOutput]:
    def run(img: np.ndarray, params_file: str) -> MethodOutput:
        from ur3e_perception.core import ellipse as E
        from ur3e_perception.core.hsv_cap import load_params
        from ur3e_perception.core.hybrid_cap import detect_cap_c0
        hsv = load_params(params_file, recovery='none' if variant == 'C0a' else 'highlight')
        r = detect_cap_c0(img, hsv, variant=variant)
        vis = img.copy()
        for c in r.candidates:
            col = (0, 220, 0) if c is r.selected else (0, 0, 255)
            cv2.drawContours(vis, [c.contour.reshape(-1, 1, 2).astype(np.int32)], -1, col, 1 if c is not r.selected else 2)
            x0, y0 = c.bbox[:2].astype(int)
            cv2.putText(vis, f"{c.total:.2f} {'+'.join(c.evidence) or 'no-ev'}", (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
        d = r.frame.detections[0] if r.frame.detections else None
        if d is not None and d.rim_ellipse is not None:
            cv2.polylines(vis, [np.round(E.sample(d.rim_ellipse) * 16).astype(np.int32)], True, (255, 255, 0), 2, cv2.LINE_AA, 4)
        cv2.putText(vis, f"{variant}: {r.reason or 'cap'} | rim: {r.rim_source or r.rim_reason}", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        m = {'reject_reason': r.reason or 'accepted', 'rim_reason': r.rim_reason or 'valid', 'rim_source': r.rim_source,
             'n_colour_candidates': float(len(r.candidates))}
        if r.selected is not None:
            m.update(total=r.selected.total, evidence='+'.join(r.selected.evidence), **{f's_{k}': v for k, v in r.selected.scores.items()})
        return MethodOutput(r.frame, m, vis, list(r.selected.rim_ellipses) if r.selected is not None else [])
    return run


METHODS['C0a'] = _method_c0('C0a')
METHODS['C0b'] = _method_c0('C0b')
RIM_MATCH_IOU = 0.80


def reproducible(threads: int = 1, seed: int = 0) -> dict:
    """Reproducible evaluation settings (01/12/2026): with multi-threaded OpenCV, a B1b decision lying right at its
    acceptance threshold flipped between processes (c09 000054); with ONE OpenCV thread it never did. Call at the
    start of every evaluation script and store the returned settings with the results."""
    import os
    import platform
    import subprocess
    cv2.setNumThreads(int(threads))
    cv2.setRNGSeed(int(seed))
    np.random.seed(int(seed))
    try:
        commit = subprocess.run(['git', '-C', str(Path(__file__).resolve().parent), 'rev-parse', '--short', 'HEAD'],
                                capture_output=True, text=True).stdout.strip()
    except Exception:  # noqa: BLE001
        commit = ''
    reproducible.last = dict(opencv_threads=cv2.getNumThreads(), opencv=cv2.__version__, numpy=np.__version__,
                             seed=int(seed), python=platform.python_version(),
                             pythonhashseed=os.environ.get('PYTHONHASHSEED', 'random'), git_commit=commit)
    return reproducible.last


reproducible.last = None


def params_for(method: str, hsv_params: Optional[str], geom_params: Optional[str]) -> str:
    """A-family methods take an HSV profile, the B family a geometric parameter file ('' = generic defaults)."""
    return (hsv_params or '') if method.startswith(('A', 'C')) else (geom_params or '')


@dataclass
class ImageItem:
    name: str
    image: np.ndarray
    label: Optional[dict] = None          # from labels.yaml


def load_images(folder, labels_file=None) -> List[ImageItem]:
    folder = Path(folder)
    labels = yaml.safe_load((folder / 'labels.yaml').read_text()) if (folder / 'labels.yaml').is_file() else {}
    labels = dict(labels or {})
    if labels_file:                         # external file: {<dataset folder name>: {<image>: {...}}}
        doc = yaml.safe_load(Path(labels_file).read_text()) or {}
        base = folder.name[:-4] if folder.name.endswith('_raw') else folder.name   # D2 '<name>_raw' folders
        ext = doc.get(folder.name, doc.get(base, {}))
        for name, lab in (ext or {}).items():
            labels[name] = {**labels.get(name, {}), **lab}
    if (folder / 'frames.csv').is_file():                      # D2 dataset
        with (folder / 'frames.csv').open() as f:
            files = [folder / row['file'] for row in csv.DictReader(f)]
    else:
        gt_files = {v.get('mask') for v in labels.values() if isinstance(v, dict)}
        files = sorted(p for p in folder.iterdir() if p.suffix.lower() in ('.png', '.jpg', '.jpeg')
                       and not p.stem.endswith(('_mask', '_annotated')) and p.name not in gt_files)
    items = []
    for p in files:
        img = cv2.imread(str(p))
        if img is None:
            raise OSError(f'cannot read {p}')
        lab = labels.get(p.name)
        if lab and lab.get('mask'):
            m = cv2.imread(str(folder / lab['mask']), cv2.IMREAD_GRAYSCALE)
            lab = {**lab, 'mask_array': m > 127}
        items.append(ImageItem(p.name, img, lab))
    return items


def iou(a: np.ndarray, b: np.ndarray) -> float:
    u = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / u) if u else 1.0


def evaluate(items: List[ImageItem], method: str, params_file: str) -> List[dict]:
    rows = []
    for it in items:
        out = METHODS[method](it.image, params_file)
        dets = sorted(out.frame.detections, key=lambda d: d.score or 0.0, reverse=True)
        d = dets[0] if dets else None
        rim = d.rim_ellipse if (d is not None and d.rim_ellipse is not None) else None
        row = dict(image=it.name, method=method, n_accepted=len(dets), rejected=out.frame.rejected_candidates,
                   best_score=d.score if d else None,
                   center_u=d.center[0] if (d is not None and d.center is not None) else None,
                   center_v=d.center[1] if (d is not None and d.center is not None) else None,
                   area_px=d.area_px if d else None,
                   rim_cx=rim[0] if rim is not None else None, rim_cy=rim[1] if rim is not None else None,
                   rim_a=rim[2] if rim is not None else None, rim_b=rim[3] if rim is not None else None,
                   rim_theta=rim[4] if rim is not None else None,
                   n_candidates=len(out.candidate_ellipses) if out.candidate_ellipses is not None else None,
                   processing_ms=1e3 * out.frame.processing_time_s, **{f'm_{k}': v for k, v in out.metrics.items()},
                   gt_cap=None, center_err_px=None, iou=None, rim_labelled=False)
        lab = it.label
        if lab is not None:
            row['gt_cap'] = bool(lab.get('cap', True))
            if d is not None and d.center is not None and lab.get('center') is not None:
                row['center_err_px'] = float(np.hypot(*(np.asarray(d.center) - np.asarray(lab['center'], float))))
            gt_rim = lab.get('rim_ellipse')
            if (gt_rim is not None and lab.get('rim_visibility', 'full') != 'unidentifiable'
                    and lab.get('rim_qa', 'accepted') == 'accepted' and out.candidate_ellipses is not None):
                from ur3e_perception.core import ellipse as E
                gt_rim = np.asarray(gt_rim, float)
                ious = [E.iou(c, gt_rim) for c in out.candidate_ellipses]
                row.update(rim_labelled=True, rim_visibility=lab.get('rim_visibility', 'full'),
                           rim_best_candidate_iou=max(ious) if ious else 0.0,
                           rim_candidate_hit=bool(ious and max(ious) >= RIM_MATCH_IOU))
                if rim is not None:
                    err = E.compare(rim, gt_rim)
                    row.update(rim_iou=err.iou, rim_center_err_px=err.center_px, rim_a_err_px=err.a_px,
                               rim_b_err_px=err.b_px,
                               rim_orient_err_deg=None if err.orientation_rad is None else float(np.degrees(err.orientation_rad)),
                               rim_selected_ok=err.iou >= RIM_MATCH_IOU)
                else:
                    row['rim_selected_ok'] = False
            if d is not None and d.mask is not None and lab.get('mask_array') is not None:
                row['iou'] = iou(d.mask, lab['mask_array'])
        rows.append(row)
    return rows


def summarise(rows: List[dict]) -> dict:
    def pct(a, q):
        return float(np.percentile(a, q)) if len(a) else None
    ms = [r['processing_ms'] for r in rows]
    pos = [r for r in rows if r['gt_cap'] is not False]                  # unlabelled images count as positives
    neg = [r for r in rows if r['gt_cap'] is False]
    errs = [r['center_err_px'] for r in rows if r['center_err_px'] is not None]
    ious = [r['iou'] for r in rows if r['iou'] is not None]
    rim = [r for r in rows if r.get('rim_labelled')]
    sel_ok = [r for r in rim if r.get('rim_selected_ok')]
    hits = [r for r in rim if r.get('rim_candidate_hit')]
    def med(key, rs):
        v = [r[key] for r in rs if r.get(key) is not None]
        return float(np.median(v)) if v else None
    rim_summary = dict(n_rim_labelled=len(rim),
                       rim_candidate_recall=len(hits) / len(rim) if rim else None,
                       rim_selection_accuracy=len(sel_ok) / len(rim) if rim else None,
                       rim_selection_given_candidate=(sum(bool(r.get('rim_selected_ok')) for r in hits) / len(hits)) if hits else None,
                       rim_center_err_px_median_ok=med('rim_center_err_px', sel_ok),
                       rim_iou_median_ok=med('rim_iou', sel_ok),
                       rim_orient_err_deg_median_ok=med('rim_orient_err_deg', sel_ok)) if rim else {}
    return dict(**rim_summary, n_images=len(rows), n_positive=len(pos), n_negative=len(neg),
                detected_on_positive=sum(r['n_accepted'] >= 1 for r in pos),
                single_detection_on_positive=sum(r['n_accepted'] == 1 for r in pos),
                false_positive_images=sum(r['n_accepted'] >= 1 for r in neg),
                processing_ms_median=pct(ms, 50), processing_ms_p95=pct(ms, 95),
                score_median=pct([r['best_score'] for r in rows if r['best_score'] is not None], 50),
                center_err_px_median=pct(errs, 50), center_err_px_max=max(errs) if errs else None,
                iou_mean=float(np.mean(ious)) if ious else None, n_labelled=sum(r['gt_cap'] is not None for r in rows))


def write_results(out_dir, results: Dict[str, List[dict]], params_file: str, input_dir) -> Path:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for method, rows in results.items():
        keys = list(dict.fromkeys(k for r in rows for k in r))
        with (out_dir / f'{method}_per_image.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            for r in rows:
                w.writerow({k: ('' if r.get(k) is None else (f'{r[k]:.4f}' if isinstance(r[k], float) else r[k])) for k in keys})
    summary = {'input': str(input_dir), 'params_file': str(params_file), 'settings': reproducible.last,
               'methods': {m: summarise(rows) for m, rows in results.items()}}
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=1))
    return out_dir / 'summary.json'


def overlay_sheet(items: List[ImageItem], methods: List[str], params_file: str, geom_params: str = '',
                  scale: float = 0.5) -> np.ndarray:
    """One row per image, one column per method (method overlays), labelled."""
    rows = []
    for it in items:
        tiles = []
        for m in methods:
            out = METHODS[m](it.image, params_for(m, params_file, geom_params))
            t = cv2.resize(out.overlay if out.overlay is not None else it.image, None, fx=scale, fy=scale)
            n = len(out.frame.detections)
            cv2.putText(t, f'{m} {it.name[:14]} det={n}', (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 255) if n == 1 else (0, 0, 255), 1, cv2.LINE_AA)
            tiles.append(t)
        rows.append(np.hstack(tiles))
    return np.vstack(rows)
