"""Evaluation protocol shared by all cap detectors (A0/A1/A2 now; B, C later). Pure, no ROS.

A detector is a function `(image_bgr, params_file) -> MethodOutput` registered in METHODS. Every method returns the
common `DetectionFrame` plus optional method-specific metrics, so the same evaluation, tables and overlays work for
all of them.

Inputs (`load_images`):
- a D2 dataset folder (images/*.png + frames.csv, written by hsv_tuner recording or dataset_recorder), or
- a plain folder of PNG/JPG images (e.g. snapshots/*_raw.png).
Optional ground truth: `labels.yaml` in the input folder:
    <image file name>: {cap: true|false, center: [u, v], mask: <png, white = cap region>}
`cap: false` marks a negative image (no cap: any detection is a false positive). `center`/`mask` are optional.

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


METHODS: Dict[str, Callable[[np.ndarray, str], MethodOutput]] = {
    'A0': _method_a('none'), 'A1': _method_a('hull'), 'A2': _method_a('highlight'),
}


@dataclass
class ImageItem:
    name: str
    image: np.ndarray
    label: Optional[dict] = None          # from labels.yaml


def load_images(folder) -> List[ImageItem]:
    folder = Path(folder)
    labels = yaml.safe_load((folder / 'labels.yaml').read_text()) if (folder / 'labels.yaml').is_file() else {}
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
        row = dict(image=it.name, method=method, n_accepted=len(dets), rejected=out.frame.rejected_candidates,
                   best_score=d.score if d else None, center_u=d.center[0] if d else None,
                   center_v=d.center[1] if d else None, area_px=d.area_px if d else None,
                   processing_ms=1e3 * out.frame.processing_time_s, **{f'm_{k}': v for k, v in out.metrics.items()},
                   gt_cap=None, center_err_px=None, iou=None)
        lab = it.label
        if lab is not None:
            row['gt_cap'] = bool(lab.get('cap', True))
            if d is not None and lab.get('center') is not None:
                row['center_err_px'] = float(np.hypot(*(np.asarray(d.center) - np.asarray(lab['center'], float))))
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
    return dict(n_images=len(rows), n_positive=len(pos), n_negative=len(neg),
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
    summary = {'input': str(input_dir), 'params_file': str(params_file),
               'methods': {m: summarise(rows) for m, rows in results.items()}}
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=1))
    return out_dir / 'summary.json'


def overlay_sheet(items: List[ImageItem], methods: List[str], params_file: str, scale: float = 0.5) -> np.ndarray:
    """One row per image, one column per method (method overlays), labelled."""
    rows = []
    for it in items:
        tiles = []
        for m in methods:
            out = METHODS[m](it.image, params_file)
            t = cv2.resize(out.overlay if out.overlay is not None else it.image, None, fx=scale, fy=scale)
            n = len(out.frame.detections)
            cv2.putText(t, f'{m} {it.name[:14]} det={n}', (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 255) if n == 1 else (0, 0, 255), 1, cv2.LINE_AA)
            tiles.append(t)
        rows.append(np.hstack(tiles))
    return np.vstack(rows)
