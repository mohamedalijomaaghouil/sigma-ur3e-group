"""Analyse the D435 ArUco session (PHYSICAL data, no ground truth). Input: detections.csv
(from export_bag.py). Output: metrics.json, static_segments.csv, plots/.
  python3 experiments/perception/2026-11-30_aruco_d435/analyse.py
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = Path(__file__).resolve().parent
TARGET = '0'
MAX_GAP = 3           # frames bridged inside a tracking span
STATIC_WIN = 30       # frames (1 s) per static window
STATIC_MAX_STD = 0.5  # px: centre std below this -> window considered static (cube resting, not hand-held)

d = pd.read_csv(HERE / 'detections.csv', dtype={'marker_ids': str})
d['marker_ids'] = d.marker_ids.fillna('')
n = len(d)
t = (d.stamp_s - d.stamp_s.iloc[0]).values
det = d.detected.fillna(0).astype(int).values.astype(bool)
C = d[[f'c{k}_{a}' for k in range(4) for a in 'uv']].values.reshape(n, 4, 2)


def diag_center(c):
    h = lambda p: np.array([p[0], p[1], 1.0])  # noqa: E731
    x = np.cross(np.cross(h(c[0]), h(c[2])), np.cross(h(c[1]), h(c[3])))
    return x[:2] / x[2]


ctr = np.full((n, 2), np.nan)
side = np.full(n, np.nan)
for i in np.where(det)[0]:
    ctr[i] = diag_center(C[i])
    side[i] = np.mean(np.linalg.norm(np.roll(C[i], -1, 0) - C[i], axis=1))

# tracking spans and short dropouts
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
short_gaps = [(a, b) for k, (v, a, b) in enumerate(runs) if not v and 0 < k < len(runs) - 1 and b - a + 1 <= MAX_GAP]
long_losses = [(a, b) for k, (v, a, b) in enumerate(runs) if not v and b - a + 1 > MAX_GAP]

# static segments: consecutive static windows merged
static = np.zeros(n, bool)
for a in range(n - STATIC_WIN + 1):
    if det[a:a + STATIC_WIN].all() and ctr[a:a + STATIC_WIN].std(0).max() < STATIC_MAX_STD:
        static[a:a + STATIC_WIN] = True
segs, s = [], None
for i in range(n + 1):
    if i < n and static[i] and s is None:
        s = i
    elif (i == n or not static[i]) and s is not None:
        segs.append((s, i - 1))
        s = None
seg_rows = []
for a, b in segs:
    w = C[a:b + 1]
    corner_std = np.sqrt(((w - w.mean(0)) ** 2).sum(2).mean(0))   # per corner, RMS distance to mean [px]
    seg_rows.append(dict(start_frame=a, end_frame=b, start_s=round(t[a], 2), duration_s=round(t[b] - t[a], 2),
                         frames=b - a + 1, side_px=round(float(np.nanmean(side[a:b + 1])), 1),
                         corner_std_px_mean=round(float(corner_std.mean()), 4),
                         corner_std_px_max=round(float(corner_std.max()), 4),
                         center_std_px=round(float(np.sqrt((ctr[a:b + 1].var(0)).sum())), 4)))
pd.DataFrame(seg_rows).to_csv(HERE / 'static_segments.csv', index=False)

ids = d.marker_ids.str.split().explode().dropna()
others = ids[ids != TARGET]
dt = 1e3 * np.diff(d.stamp_s.values)
lat = 1e3 * (d.received_s - d.stamp_s).dropna()
metrics = {
    'schema_version': 1, 'subsystem': 'perception', 'experiment_id': HERE.name,
    'title': 'ArUco detector on the RealSense D435 through ROS 2 (physical)',
    'date': '2026-11-30', 'validation_level': 'hardware (camera only, no robot)', 'data_kind': 'physical',
    'frames': n, 'duration_s': round(float(t[-1]), 1),
    'camera_frame_interval_ms': {'median': round(float(np.median(dt)), 2), 'max': round(float(dt.max()), 2),
                                 'intervals_over_1p5_periods': int((dt > 1.5 * np.median(dt)).sum())},
    'frames_with_target': int(det.sum()),
    'detection_rate_within_tracking_spans': round(det_in_span / in_span, 4) if in_span else None,
    'tracking_spans': len(spans), 'short_dropouts': len(short_gaps), 'long_losses': len(long_losses),
    'long_loss_durations_s': [round(t[b] - t[a] + t[1] - t[0], 2) for a, b in long_losses],
    'marker_side_px_detected': {'min': round(float(np.nanmin(side)), 1), 'median': round(float(np.nanmedian(side)), 1),
                                'max': round(float(np.nanmax(side)), 1)},
    'static_segments': seg_rows,
    'non_target_markers_decoded': {'count': int(len(others)), 'ids': sorted(set(others))},
    'image_stamp_to_detection_received_ms': {'median': round(float(lat.median()), 1),
                                             'p95': round(float(lat.quantile(0.95)), 1)},
}
(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))

(HERE / 'plots').mkdir(exist_ok=True)
fig, ax = plt.subplots(3, 1, figsize=(11, 6.5), sharex=True)
ax[0].fill_between(t, det.astype(int), step='post', color='#2ca02c', alpha=0.6)
for a, b in segs:
    ax[0].axvspan(t[a], t[b], color='#1f77b4', alpha=0.25)
ax[0].set_yticks([0, 1]); ax[0].set_yticklabels(['not found', 'detected'])
ax[0].set_title('ArUco ID 0 on the D435 (640x480@30) — PHYSICAL, no ground truth. Blue: static segments')
ax[1].plot(t, side, '.', ms=2); ax[1].set_ylabel('marker side [px]')
ax[2].plot(t, ctr[:, 0], '.', ms=2, label='u'); ax[2].plot(t, ctr[:, 1], '.', ms=2, label='v')
ax[2].set_ylabel('centre [px]'); ax[2].set_xlabel('time [s]'); ax[2].legend(loc='upper right')
for a in ax:
    a.grid(alpha=0.3)
fig.tight_layout(); fig.savefig(HERE / 'plots' / 'timeline.png', dpi=130); plt.close(fig)
if segs:
    a, b = max(segs, key=lambda s: s[1] - s[0])
    fig, axes = plt.subplots(1, 4, figsize=(12, 3.2))
    for k, axk in enumerate(axes):
        w = C[a:b + 1, k] - C[a:b + 1, k].mean(0)
        axk.plot(w[:, 0], w[:, 1], '.', ms=3, alpha=0.5)
        axk.set_aspect('equal'); axk.set_title(f'corner {k}'); axk.grid(alpha=0.3)
        lim = max(0.05, np.abs(w).max() * 1.1); axk.set_xlim(-lim, lim); axk.set_ylim(lim, -lim)
        axk.set_xlabel('du [px]')
    axes[0].set_ylabel('dv [px]')
    fig.suptitle(f'Static repeatability, longest static segment ({b - a + 1} frames, side ≈ {np.nanmean(side[a:b+1]):.0f} px)')
    fig.tight_layout(); fig.savefig(HERE / 'plots' / 'static_scatter.png', dpi=130); plt.close(fig)
print(json.dumps({k: v for k, v in metrics.items() if k != 'static_segments'}, indent=1))
print(pd.DataFrame(seg_rows).to_string())
