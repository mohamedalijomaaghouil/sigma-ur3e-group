"""B1a (EDCircles + geometric selection) vs the baselines on the B01 DEVELOPMENT data (not independent validation).

  python3 analyse.py            (ur3e_perception workspace sourced)

References:
- ANNOTATED: the 21 accepted manual rim annotations (../2026-12-01_rim_annotation_B01, QA rule).
- PROPAGATED (static bottle): in c01 (top view), c04 (far) and c06 (distractors) the bottle did not move (annotated
  rims within ~2 px over the recording; live centroid std <= 0.2 px), so the mean annotated rim of the condition is
  the reference for ALL its frames. Reported separately from the annotated set.
- ABSENT: c09 (no bottle): any detection is a false positive (first half empty scene, second half blue objects).
- The 5 REJECTED annotations are NOT evidence of absence: qualitative overlays only.
Match = IoU >= 0.80 with the reference; 'other object' = IoU < 0.30; in between = inaccurate.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.cap_eval import METHODS, load_images, reproducible

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RAW = REPO / 'data' / 'perception' / '2026-12-01_B01_A2_validation'
PROFILE = REPO / 'ros2_ws' / 'src' / 'ur3e_perception' / 'config' / 'cap_geometry' / 'generic.yaml'
LABELS = HERE.parent / '2026-12-01_rim_annotation_B01' / 'rim_labels_B01.yaml'
METHOD_LIST = ['B0', 'R1', 'R2', 'B1a']
STATIC = ('c01', 'c04', 'c06')
OUT = HERE / 'results'


def pct(v, q):
    return float(np.percentile(v, q)) if len(v) else None


def main():
    settings = reproducible()            # single-threaded OpenCV + fixed seeds: reproducible results
    OUT.mkdir(exist_ok=True)
    (OUT / 'qualitative').mkdir(exist_ok=True)
    with (RAW / 'session_log.csv').open() as f:
        log = {r['condition']: r for r in csv.DictReader(f)}
    labels = yaml.safe_load(LABELS.read_text())
    rows = []
    for cond in sorted(log):
        e = log[cond]
        name = e['dataset']
        items = load_images(RAW / f'{name}_raw')
        ann = labels.get(name, {})
        acc = {k: np.asarray(v['rim_ellipse']) for k, v in ann.items() if v.get('rim_qa') == 'accepted'}
        rej = {k for k, v in ann.items() if v.get('rim_qa') == 'rejected'}
        static_ref = np.mean(list(acc.values()), axis=0) if (cond in STATIC and acc) else None
        st = {}
        with (RAW / f'{name}_raw' / 'frames.csv').open() as f:
            st = {Path(r['file']).name: float(r['stamp']) for r in csv.DictReader(f)}
        t_mid = np.median(list(st.values()))
        for it in items:
            for m in METHOD_LIST:
                out = METHODS[m](it.image, str(PROFILE))
                d = out.frame.detections[0] if out.frame.detections else None
                sel = d.rim_ellipse if d is not None else None
                cands = out.candidate_ellipses or []
                r = dict(cond=cond, name=e['name'], image=it.name, method=m, ms=1e3 * out.frame.processing_time_s,
                         detected=sel is not None, reason=out.metrics.get('reject_reason', 'accepted' if sel is not None else 'none'),
                         n_cand=len(cands), half='first' if st[it.name] < t_mid else 'second',
                         ref=None, iou=None, cand_hit=None, cerr=None, aerr=None, berr=None, oerr=None)
                ref = acc.get(it.name)
                if ref is not None:
                    r['ref'] = 'annotated'
                elif static_ref is not None:
                    ref, r['ref'] = static_ref, 'propagated'
                elif it.name in rej:
                    r['ref'] = 'rejected_annotation'
                elif cond == 'c09':
                    r['ref'] = 'absent'
                if ref is not None and r['ref'] in ('annotated', 'propagated'):
                    ious = [E.iou(c, ref) for c in cands]
                    r['cand_hit'] = bool(ious and max(ious) >= 0.8)
                    if sel is not None:
                        err = E.compare(sel, ref)
                        r.update(iou=err.iou, cerr=err.center_px, aerr=err.a_px, berr=err.b_px,
                                 oerr=None if err.orientation_rad is None else float(np.degrees(err.orientation_rad)))
                if m in ('R2', 'B1a') and (r['ref'] == 'rejected_annotation' or (r['ref'] == 'absent' and sel is not None and len(list((OUT / 'qualitative').glob(f'c09_{m}_*'))) < 3)
                                           or (cond in ('c02', 'c06') and r['ref'] == 'propagated' and (r['iou'] or 0) < 0.3 and sel is not None
                                               and len(list((OUT / 'qualitative').glob(f'{cond}_{m}_*'))) < 3)):
                    cv2.imwrite(str(OUT / 'qualitative' / f"{cond}_{m}_{Path(it.name).stem}.jpg"), out.overlay, [cv2.IMWRITE_JPEG_QUALITY, 88])
                rows.append(r)
    keys = list(rows[0])
    with (OUT / 'per_frame.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    S = {}
    for m in METHOD_LIST:
        R = [r for r in rows if r['method'] == m]
        a = [r for r in R if r['ref'] == 'annotated']
        pr = [r for r in R if r['ref'] == 'propagated']
        c06 = [r for r in pr if r['cond'] == 'c06']
        ab = [r for r in R if r['ref'] == 'absent']
        ok = [r for r in a + pr if (r['iou'] or 0) >= 0.8]
        def sel_stats(X):
            return dict(n=len(X), candidate_recall=float(np.mean([r['cand_hit'] for r in X])) if X else None,
                        correct=sum((r['iou'] or 0) >= 0.8 for r in X), other_object=sum(r['detected'] and (r['iou'] or 0) < 0.3 for r in X),
                        inaccurate=sum(r['detected'] and 0.3 <= (r['iou'] or 0) < 0.8 for r in X), no_detection=sum(not r['detected'] for r in X))
        S[m] = dict(annotated=sel_stats(a), propagated=sel_stats(pr),
                    propagated_by_condition={c: sel_stats([r for r in pr if r['cond'] == c]) for c in STATIC},
                    distractor_c06=sel_stats(c06),
                    absent_c09=dict(n=len(ab), false_positive=sum(r['detected'] for r in ab),
                                    fp_empty_half=sum(r['detected'] for r in ab if r['half'] == 'first'),
                                    fp_distractor_half=sum(r['detected'] for r in ab if r['half'] == 'second'),
                                    n_empty_half=sum(r['half'] == 'first' for r in ab)),
                    accuracy_correct=dict(n=len(ok), centre_px_median=pct([r['cerr'] for r in ok], 50), centre_px_p95=pct([r['cerr'] for r in ok], 95),
                                          a_px_abs_median=pct([abs(r['aerr']) for r in ok], 50), b_px_abs_median=pct([abs(r['berr']) for r in ok], 50),
                                          orient_deg_median=pct([r['oerr'] for r in ok if r['oerr'] is not None], 50),
                                          iou_median=pct([r['iou'] for r in ok], 50)),
                    latency_ms=dict(p50=pct([r['ms'] for r in R], 50), p95=pct([r['ms'] for r in R], 95)),
                    detection_rate_by_condition={c: float(np.mean([r['detected'] for r in R if r['cond'] == c])) for c in sorted(log)},
                    reasons={k: sum(r['reason'] == k for r in R) for k in sorted({r['reason'] for r in R})})
    S['_settings'] = settings
    (OUT / 'summary.json').write_text(json.dumps(S, indent=1))
    L = ['| | ' + ' | '.join(METHOD_LIST) + ' |', '| --- |' + ' --- |' * len(METHOD_LIST)]
    def row(label, f):
        L.append(f'| {label} | ' + ' | '.join(f(S[m]) for m in METHOD_LIST) + ' |')
    row('candidate recall, annotated (21)', lambda s: f"{s['annotated']['candidate_recall']:.2f}")
    row('correct rim selected, annotated (21)', lambda s: f"{s['annotated']['correct']}/{s['annotated']['n']}")
    row('  other object / inaccurate / none', lambda s: f"{s['annotated']['other_object']} / {s['annotated']['inaccurate']} / {s['annotated']['no_detection']}")
    row('correct rim selected, propagated static (c01+c04+c06)', lambda s: f"{s['propagated']['correct']}/{s['propagated']['n']}")
    row('distractor frames c06: correct / OTHER OBJECT / none', lambda s: f"{s['distractor_c06']['correct']} / {s['distractor_c06']['other_object']} / {s['distractor_c06']['no_detection']} (of {s['distractor_c06']['n']})")
    row('cap absent c09: false positives (empty / blue objects)', lambda s: f"{s['absent_c09']['false_positive']}/{s['absent_c09']['n']} ({s['absent_c09']['fp_empty_half']} / {s['absent_c09']['fp_distractor_half']})")
    row('rim accuracy (correct sel.): centre p50 / p95 [px]', lambda s: '-' if s['accuracy_correct']['centre_px_median'] is None else f"{s['accuracy_correct']['centre_px_median']:.2f} / {s['accuracy_correct']['centre_px_p95']:.2f}")
    row('  semi-axes a / b abs. error p50 [px]', lambda s: '-' if s['accuracy_correct']['a_px_abs_median'] is None else f"{s['accuracy_correct']['a_px_abs_median']:.2f} / {s['accuracy_correct']['b_px_abs_median']:.2f}")
    row('latency p50 / p95 [ms]', lambda s: f"{s['latency_ms']['p50']:.1f} / {s['latency_ms']['p95']:.1f}")
    (OUT / 'table.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
    print('\nB1a detection rate by condition:', {c: round(v, 2) for c, v in S['B1a']['detection_rate_by_condition'].items()})
    print('B1a reasons:', S['B1a']['reasons'])


if __name__ == '__main__':
    main()
