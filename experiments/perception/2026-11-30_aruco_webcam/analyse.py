"""Analyse the webcam ArUco run (PHYSICAL data). Reads detections.csv (copied from
data/perception/2026-11-30_aruco_webcam/, whose video is not in git because it shows people).
  python3 experiments/perception/2026-11-30_aruco_webcam/analyse.py
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = Path(__file__).resolve().parent
MAX_GAP = 3       # frames: a miss of <= 3 frames between detections counts as a dropout while tracking
WIN = 15          # frames (0.5 s at 30 fps) for the jitter windows

d = pd.read_csv(HERE / 'detections.csv')
det = d.status.eq('detected').values
n = len(d)
t = (d.stamp_s - d.stamp_s.iloc[0]).values
runs, s = [], 0
for i in range(1, n + 1):
    if i == n or det[i] != det[s]:
        runs.append((bool(det[s]), s, i - 1))
        s = i
spans, cur = [], None
for v, a, b in runs:
    if not v:
        continue
    if cur and a - cur[1] - 1 <= MAX_GAP:
        cur = (cur[0], b)
    else:
        if cur:
            spans.append(cur)
        cur = (a, b)
if cur:
    spans.append(cur)
in_span = sum(b - a + 1 for a, b in spans)
det_in_span = int(sum(det[a:b + 1].sum() for a, b in spans))
C = d[[f'c{k}_{a}' for k in range(4) for a in 'uv']].values
jit = []
for a in range(n - WIN):
    if det[a:a + WIN].all():
        w = C[a:a + WIN].reshape(WIN, 4, 2)
        jit.append(float(np.sqrt(((w - w.mean(0)) ** 2).sum(2).mean(0)).mean()))
other = d.marker_ids.dropna().astype(str).str.split().explode()
other = other[other.astype(float) != d.target_id.iloc[0]]
dt = 1e3 * np.diff(d.stamp_s)
side = np.sqrt(d.area_px.dropna())
metrics = {
    'schema_version': 1, 'subsystem': 'perception', 'experiment_id': HERE.name,
    'title': 'ArUco detector on the laptop webcam, hand-held cube (physical)',
    'date': '2026-11-30', 'validation_level': 'offline', 'data_kind': 'physical',
    'frames': n, 'duration_s': round(float(t[-1]), 1),
    'frame_interval_ms': {'median': round(float(np.median(dt)), 1), 'p95': round(float(np.percentile(dt, 95)), 1),
                          'max': round(float(dt.max()), 1)},
    'frames_with_target': int(det.sum()),
    'tracking_spans': [[int(a), int(b)] for a, b in spans],
    'detection_rate_within_tracking_spans': round(det_in_span / in_span, 3),
    'short_dropouts': {'count': sum(1 for k, (v, a, b) in enumerate(runs)
                                    if not v and 0 < k < len(runs) - 1 and b - a + 1 <= MAX_GAP),
                       'max_gap_frames': MAX_GAP},
    'marker_side_px': {'min': round(float(side.min()), 1), 'median': round(float(side.median()), 1),
                       'max': round(float(side.max()), 1)},
    'hand_held_corner_jitter_px_0p5s': {'min': round(min(jit), 3), 'median': round(float(np.median(jit)), 3),
                                        'windows': len(jit)},
    'non_target_markers_decoded': {'count': int(len(other)), 'ids': sorted(set(other.astype(float).astype(int)))},
    'processing_ms': {'median': round(float(d.processing_ms.median()), 2),
                      'p95': round(float(d.processing_ms.quantile(0.95)), 2)},
}
(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))
fig, ax = plt.subplots(2, 1, figsize=(10, 4.5), sharex=True)
ax[0].fill_between(t, det.astype(int), step='post', color='#2ca02c', alpha=0.6)
ax[0].set_yticks([0, 1]); ax[0].set_yticklabels(['not found', 'detected']); ax[0].set_title(
    'ArUco ID 0, laptop webcam, hand-held cube — PHYSICAL (no ground truth)')
ax[1].plot(t, np.sqrt(d.area_px), '.', ms=2)
ax[1].set_ylabel('marker side [px]'); ax[1].set_xlabel('time [s]')
for a in ax:
    a.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(HERE / 'plots' / 'timeline.png', dpi=130)
print(json.dumps(metrics, indent=1))
