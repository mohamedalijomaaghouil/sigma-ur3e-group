"""C0a / C0b (hybrid colour-geometry) vs A0, A2, B1a, B1b on the 581-frame B01 DEVELOPMENT data.

  python3 analyse.py            (ur3e_perception workspace sourced)

Cap-location references (an ellipse per frame):
  annotated     the 21 accepted rim annotations
  approx        the 5 REJECTED rim annotations, used for LOCATION ONLY (their clicks still show where the cap is)
  propagated    c01 / c04 / c06: the bottle did not move -> mean annotated rim of the condition for all frames
  absent        c09: no cap
Correct identification: EXACTLY ONE detection, located on the cap (position inside the reference ellipse scaled
x1.5; position = region centroid for region methods, rim centre for rim-only methods). Two or more detections =
'multiple' (the cap is not identified). Rim validity/accuracy: Detection.rim_valid / rim_ellipse vs the 21 accepted
annotations (match = IoU >= 0.8). Frames without a reference only count in the per-condition detection rates.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.cap_eval import METHODS, load_images, params_for, reproducible

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RAW = REPO / 'data' / 'perception' / '2026-12-01_B01_A2_validation'
HSV = REPO / 'ros2_ws' / 'src' / 'ur3e_perception' / 'config' / 'cap_profiles' / 'dark_blue_cap.yaml'
GEOM = REPO / 'ros2_ws' / 'src' / 'ur3e_perception' / 'config' / 'cap_geometry' / 'generic.yaml'
LABELS = HERE.parent / '2026-12-01_rim_annotation_B01' / 'rim_labels_B01.yaml'
METHOD_LIST = ['A0', 'A2', 'B1a', 'B1b', 'C0a', 'C0b']
STATIC = ('c01', 'c04', 'c06')
OUT = HERE / 'results'


def inside(pos, ref, scale=1.5):
    e = np.array([ref[0], ref[1], ref[2] * scale, ref[3] * scale, ref[4]])
    C = E.conic(e)
    h = np.array([pos[0], pos[1], 1.0])
    return float(h @ C @ h) <= 0


def pct(v, q):
    return float(np.percentile(v, q)) if len(v) else None


def main():
    settings = reproducible()            # single-threaded OpenCV + fixed seeds: reproducible results
    OUT.mkdir(exist_ok=True)
    (OUT / 'images').mkdir(exist_ok=True)
    with (RAW / 'session_log.csv').open() as f:
        log = {r['condition']: r for r in csv.DictReader(f)}
    labels = yaml.safe_load(LABELS.read_text())
    rows, keep = [], {}
    for cond in sorted(log):
        name = log[cond]['dataset']
        ann = labels.get(name, {})
        acc = {k: np.asarray(v['rim_ellipse']) for k, v in ann.items() if v.get('rim_qa') == 'accepted'}
        apx = {k: np.asarray(v['rim_ellipse']) for k, v in ann.items() if v.get('rim_qa') == 'rejected' and v.get('rim_ellipse')}
        static_ref = np.mean(list(acc.values()), axis=0) if (cond in STATIC and acc) else None
        for it in load_images(RAW / f'{name}_raw'):
            if it.name in acc:
                ref, kind = acc[it.name], 'annotated'
            elif it.name in apx:
                ref, kind = apx[it.name], 'approx'
            elif static_ref is not None:
                ref, kind = static_ref, 'propagated'
            elif cond == 'c09':
                ref, kind = None, 'absent'
            else:
                ref, kind = None, 'none'
            for m in METHOD_LIST:
                out = METHODS[m](it.image, params_for(m, str(HSV), str(GEOM)))
                dets = out.frame.detections
                pos = []
                for d in dets:
                    pos.append(d.center if d.center is not None else (d.rim_ellipse[:2] if d.rim_ellipse is not None else None))
                n = len(dets)
                outcome = ''
                if kind in ('annotated', 'approx', 'propagated'):
                    if n == 0:
                        outcome = 'missed'
                    elif n >= 2:
                        outcome = 'multiple'
                    else:
                        outcome = 'correct' if (pos[0] is not None and inside(pos[0], ref)) else 'wrong_object'
                elif kind == 'absent':
                    outcome = 'false_positive' if n else 'correct_reject'
                d0 = dets[0] if n == 1 else None
                rim_valid = bool(d0 is not None and d0.rim_ellipse is not None and (d0.rim_valid is not False))
                r = dict(cond=cond, image=it.name, method=m, ref_kind=kind, n_det=n, outcome=outcome,
                         ms=1e3 * out.frame.processing_time_s, rim_valid=rim_valid, rim_iou=None, rim_cerr=None,
                         rim_aerr=None, rim_berr=None, reason=out.metrics.get('reject_reason', ''),
                         rim_source=out.metrics.get('rim_source', ''), evidence=out.metrics.get('evidence', ''))
                if kind == 'annotated' and rim_valid:
                    err = E.compare(d0.rim_ellipse, ref)
                    r.update(rim_iou=err.iou, rim_cerr=err.center_px, rim_aerr=err.a_px, rim_berr=err.b_px)
                rows.append(r)
                if m in ('C0a', 'C0b'):
                    keep[(cond, it.name, m)] = out.overlay
    with (OUT / 'per_frame.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    S = {}
    for m in METHOD_LIST:
        R = [r for r in rows if r['method'] == m]
        pos = [r for r in R if r['ref_kind'] in ('annotated', 'approx', 'propagated')]
        cnt = lambda X, o: sum(r['outcome'] == o for r in X)   # noqa: E731
        c06 = [r for r in pos if r['cond'] == 'c06']
        ab = [r for r in R if r['ref_kind'] == 'absent']
        ann = [r for r in R if r['ref_kind'] == 'annotated']
        dets = [r for r in R if r['n_det'] == 1]
        rim_ok = [r for r in ann if r['rim_iou'] is not None and r['rim_iou'] >= 0.8]
        S[m] = dict(
            referenced=dict(n=len(pos), correct=cnt(pos, 'correct'), wrong_object=cnt(pos, 'wrong_object'),
                            multiple=cnt(pos, 'multiple'), missed=cnt(pos, 'missed')),
            by_ref={k: dict(n=sum(r['ref_kind'] == k for r in pos), correct=cnt([r for r in pos if r['ref_kind'] == k], 'correct'))
                    for k in ('annotated', 'approx', 'propagated')},
            distractors_c06=dict(n=len(c06), correct=cnt(c06, 'correct'), wrong_object=cnt(c06, 'wrong_object'),
                                 multiple=cnt(c06, 'multiple'), missed=cnt(c06, 'missed')),
            absent_c09=dict(n=len(ab), false_positive=cnt(ab, 'false_positive')),
            rim_valid_rate_of_single_detections=float(np.mean([r['rim_valid'] for r in dets])) if dets else None,
            rim_annotated=dict(n=len(ann), rim_valid=sum(r['rim_valid'] for r in ann), rim_correct=len(rim_ok),
                               centre_px_p50=pct([r['rim_cerr'] for r in rim_ok], 50), centre_px_p95=pct([r['rim_cerr'] for r in rim_ok], 95),
                               a_abs_p50=pct([abs(r['rim_aerr']) for r in rim_ok], 50), b_abs_p50=pct([abs(r['rim_berr']) for r in rim_ok], 50)),
            per_condition={c: dict(detected=float(np.mean([r['n_det'] >= 1 for r in R if r['cond'] == c])),
                                   correct=(lambda X: f"{cnt(X, 'correct')}/{len(X)}" if X else '-')([r for r in pos if r['cond'] == c]))
                           for c in sorted(log)},
            latency_ms=dict(p50=pct([r['ms'] for r in R], 50), p95=pct([r['ms'] for r in R], 95)))
    S['_settings'] = settings
    (OUT / 'summary.json').write_text(json.dumps(S, indent=1))
    L = ['| | ' + ' | '.join(METHOD_LIST) + ' |', '| --- |' + ' --- |' * len(METHOD_LIST)]
    def row(lab, f):
        L.append(f'| {lab} | ' + ' | '.join(f(S[m]) for m in METHOD_LIST) + ' |')
    row('correct cap identification, referenced frames', lambda s: f"{s['referenced']['correct']}/{s['referenced']['n']}")
    row('  wrong object / multiple / missed', lambda s: f"{s['referenced']['wrong_object']} / {s['referenced']['multiple']} / {s['referenced']['missed']}")
    row('  annotated / approx / propagated correct', lambda s: ' / '.join(f"{s['by_ref'][k]['correct']}/{s['by_ref'][k]['n']}" for k in ('annotated', 'approx', 'propagated')))
    row('distractors c06: correct / wrong / multiple / missed', lambda s: '{correct} / {wrong_object} / {multiple} / {missed}'.format(**s['distractors_c06']))
    row('cap absent c09: false-positive frames', lambda s: f"{s['absent_c09']['false_positive']}/{s['absent_c09']['n']}")
    row('rim valid, share of single detections', lambda s: '-' if s['rim_valid_rate_of_single_detections'] is None else f"{100 * s['rim_valid_rate_of_single_detections']:.0f} %")
    row('rim valid / rim correct (21 annotated)', lambda s: f"{s['rim_annotated']['rim_valid']} / {s['rim_annotated']['rim_correct']}")
    row('rim accuracy (correct rims): centre p50 / p95 [px]', lambda s: '-' if s['rim_annotated']['centre_px_p50'] is None else f"{s['rim_annotated']['centre_px_p50']:.2f} / {s['rim_annotated']['centre_px_p95']:.2f}")
    row('latency p50 / p95 [ms]', lambda s: f"{s['latency_ms']['p50']:.1f} / {s['latency_ms']['p95']:.1f}")
    L += ['', '| condition | ' + ' | '.join(METHOD_LIST) + ' |', '| --- |' + ' --- |' * len(METHOD_LIST)]
    for c in sorted(log):
        L.append(f"| {c} {log[c]['name']} (detected; correct where referenced) | " + ' | '.join(
            f"{100 * S[m]['per_condition'][c]['detected']:.0f} %; {S[m]['per_condition'][c]['correct']}" for m in METHOD_LIST) + ' |')
    (OUT / 'table.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
    # representative images (C0b, then C0a when different): successes and failures
    picks = []
    for m in ('C0b', 'C0a'):
        R = [r for r in rows if r['method'] == m]
        for lab, sel in (('success_tilted_rim', lambda r: r['cond'] == 'c02' and r['outcome'] == 'correct' and r['rim_valid']),
                         ('success_distractor', lambda r: r['cond'] == 'c06' and r['outcome'] == 'correct'),
                         ('success_reflection', lambda r: r['cond'] == 'c05' and r['n_det'] == 1 and r['rim_valid']),
                         ('success_far', lambda r: r['cond'] == 'c04' and r['outcome'] == 'correct'),
                         ('failure_missed', lambda r: r['outcome'] == 'missed'),
                         ('failure_wrong', lambda r: r['outcome'] in ('wrong_object', 'false_positive')),
                         ('cap_no_rim', lambda r: r['n_det'] == 1 and not r['rim_valid'])):
            hits = [r for r in R if sel(r)]
            for r in hits[:: max(1, len(hits) // 2)][:2]:
                img = keep[(r['cond'], r['image'], m)]
                fn = OUT / 'images' / f"{m}_{lab}_{r['cond']}_{Path(r['image']).stem}.jpg"
                cv2.imwrite(str(fn), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
                picks.append(fn)
    print('images:', len(picks))


if __name__ == '__main__':
    main()
