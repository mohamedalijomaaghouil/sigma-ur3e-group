"""Geometric baselines B0 / R1 / R2 on the B01 development data (colour-independent), next to A0 / A1 / A2.

  python3 analyse.py            (needs the ur3e_perception workspace sourced)

Presence metrics on all frames; rim metrics (candidate recall, selection accuracy, rim accuracy) on the frames that
have a rim annotation in ../2026-12-01_rim_annotation_B01/rim_labels_B01.yaml (if present).
B-family selection rules are deliberately naive (no bottle context): see core/geom_cap.py.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from ur3e_perception.core.cap_eval import evaluate, load_images, params_for, summarise, reproducible

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RAW = REPO / 'data' / 'perception' / '2026-12-01_B01_A2_validation'
HSV = REPO / 'ros2_ws' / 'src' / 'ur3e_perception' / 'config' / 'cap_profiles' / 'dark_blue_cap.yaml'
LABELS = HERE.parent / '2026-12-01_rim_annotation_B01' / 'rim_labels_B01.yaml'
METHODS = ['A0', 'A1', 'A2', 'B0', 'R1', 'R2']
OUT = HERE / 'results'


def main():
    settings = reproducible()            # single-threaded OpenCV + fixed seeds: reproducible results
    OUT.mkdir(exist_ok=True)
    (OUT / 'per_image').mkdir(exist_ok=True)
    with (RAW / 'session_log.csv').open() as f:
        log = {r['condition']: r for r in csv.DictReader(f)}
    labels = str(LABELS) if LABELS.is_file() else None
    summary, all_rows = {}, {m: [] for m in METHODS}
    for cond in sorted(log):
        e = log[cond]
        ds = RAW / f"{e['dataset']}_raw"
        items = load_images(ds, labels)
        summary[cond] = {'name': e['name'], 'cap_present': e['cap_present'] == '1'}
        for m in METHODS:
            rows = evaluate(items, m, params_for(m, str(HSV), ''))
            all_rows[m] += rows
            keys = list(dict.fromkeys(k for r in rows for k in r))
            with (OUT / 'per_image' / f'{cond}_{e["name"]}_{m}.csv').open('w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)
            s = summarise(rows)
            acc = np.array([r['n_accepted'] for r in rows])
            s['correct_rate'] = float(((acc == 1) if summary[cond]['cap_present'] else (acc == 0)).mean())
            nc = [r['n_candidates'] for r in rows if r.get('n_candidates') is not None]
            s['candidates_median'] = float(np.median(nc)) if nc else None
            summary[cond][m] = s
    summary['all'] = {m: summarise(all_rows[m]) for m in METHODS}
    summary['_settings'] = settings
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1, default=float))
    lines = ['| Condition | ' + ' | '.join(METHODS) + ' |', '| --- |' + ' --- |' * len(METHODS)]
    for cond in sorted(log):
        lines.append(f"| {cond} {summary[cond]['name']} | " + ' | '.join(
            f"{100 * summary[cond][m]['correct_rate']:.0f} %" for m in METHODS) + ' |')
    lines.append('| time p50 / p95 [ms] | ' + ' | '.join(
        f"{summary['all'][m]['processing_ms_median']:.1f} / {summary['all'][m]['processing_ms_p95']:.1f}" for m in METHODS) + ' |')
    lines.append('| candidates per frame (median) | - | - | - | ' + ' | '.join(
        f"{np.median([summary[c][m]['candidates_median'] for c in sorted(log)]):.0f}" for m in ('B0', 'R1', 'R2')) + ' |')
    if labels:
        lines += ['', '| Rim metrics (annotated frames) | ' + ' | '.join(('B0', 'R1', 'R2')) + ' |', '| --- | --- | --- | --- |']
        for key, lab in (('n_rim_labelled', 'annotated rims'), ('rim_candidate_recall', 'candidate recall'),
                         ('rim_selection_accuracy', 'selection accuracy'), ('rim_selection_given_candidate', 'selection | candidate'),
                         ('rim_center_err_px_median_ok', 'centre error [px] (correct selections)'),
                         ('rim_iou_median_ok', 'IoU (correct selections)')):
            vals = [summary['all'][m].get(key) for m in ('B0', 'R1', 'R2')]
            lines.append(f'| {lab} | ' + ' | '.join('-' if v is None else (f'{v:.2f}' if isinstance(v, float) else str(v)) for v in vals) + ' |')
    (OUT / 'table.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
