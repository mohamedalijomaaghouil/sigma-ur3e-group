"""Offline evaluation of cap detectors on a folder of images (no ROS). Shared protocol for methods A, B, C.

  ros2 run ur3e_perception cap_eval --input <D2 dataset | image folder> --params <HSV profile.yaml> \
      [--geom-params <geometric params.yaml>] [--labels <labels.yaml>] --methods A0,A1,A2,B0,R1,R2 --out <dir> [--sheet]

Writes <out>/<method>_per_image.csv, <out>/summary.json and, with --sheet, <out>/overlays.png (one row per image,
one column per method). Ground truth is optional (labels.yaml in the input folder, see core/cap_eval.py).
"""
from __future__ import annotations

import argparse
import json

import cv2

from ur3e_perception.core.cap_eval import METHODS, evaluate, load_images, overlay_sheet, params_for, reproducible, write_results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--input', required=True)
    ap.add_argument('--params', default='', help='HSV profile YAML (A family)')
    ap.add_argument('--geom-params', default='', help='geometric parameter YAML (B family; empty = generic defaults)')
    ap.add_argument('--labels', default='', help='external labels file (e.g. rim annotations), keyed by dataset name')
    ap.add_argument('--methods', default='A0,A1,A2', help=f'comma list from {sorted(METHODS)}')
    ap.add_argument('--out', required=True)
    ap.add_argument('--sheet', action='store_true', help='also write overlays.png')
    a = ap.parse_args(argv)
    methods = [m.strip() for m in a.methods.split(',') if m.strip()]
    unknown = [m for m in methods if m not in METHODS]
    if unknown:
        ap.error(f'unknown methods {unknown}; available {sorted(METHODS)}')
    if any(m.startswith('A') for m in methods) and not a.params:
        ap.error('A-family methods need --params (HSV profile)')
    reproducible()                                   # single-threaded OpenCV, fixed seeds (recorded in summary.json)
    items = load_images(a.input, a.labels or None)
    results = {m: evaluate(items, m, params_for(m, a.params, a.geom_params)) for m in methods}
    path = write_results(a.out, results, a.params, a.input)
    if a.sheet:
        cv2.imwrite(f'{a.out}/overlays.png', overlay_sheet(items, methods, a.params, a.geom_params))
    print(json.dumps(json.loads(path.read_text())['methods'], indent=1))


if __name__ == '__main__':
    main()
