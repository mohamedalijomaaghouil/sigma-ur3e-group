"""Compare the benchmark runs (PHYSICAL data; static cube, no ground truth).
  python3 experiments/perception/2026-11-30_d435_rate_benchmark/analyse.py
Reads runs/<profile>/{camera_info_stamps,corners,timing,cpu}.csv and camera_info.yaml.
Writes metrics.json, summary.csv and plots/.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
RUNS = sorted((HERE / 'runs').iterdir(), key=lambda p: (int(p.name.split('_')[1][:-2]), p.name))
DATASHEET_HFOV_16_9_DEG = 69.0   # D435 RGB, 16:9 profiles (Intel datasheet: 69° x 42°)


def stats(x):
    x = np.asarray(x, float)
    return {'median': round(float(np.median(x)), 3), 'p95': round(float(np.percentile(x, 95)), 3),
            'max': round(float(np.max(x)), 3)}


def analyse(run):
    w, h, fps = run.name.replace('hz', '').replace('x', '_').split('_')
    w, h, fps = int(w), int(h), int(fps)
    period = 1.0 / fps
    info = pd.read_csv(run / 'camera_info_stamps.csv')
    t0, t1 = info.stamp_s.min(), info.stamp_s.max()
    span = t1 - t0
    dt = np.diff(np.sort(info.stamp_s.values))
    dropped = int(sum(max(0, round(d / period) - 1) for d in dt if d > 1.5 * period))
    tim = pd.read_csv(run / 'timing.csv')
    tim = tim[(tim.stamp_s >= t0) & (tim.stamp_s <= t1)]
    corn = pd.read_csv(run / 'corners.csv', dtype={'marker_ids': str})
    corn = corn[(corn.stamp_s >= t0) & (corn.stamp_s <= t1)]
    cpu = pd.read_csv(run / 'cpu.csv')
    ci = yaml.safe_load((run / 'camera_info.yaml').read_text())
    K = np.array(ci['K']).reshape(3, 3)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    # latency trend: linear fit of age at publish vs time
    tt = tim.stamp_s.values - t0
    slope_ms_per_min = float(np.polyfit(tt, tim.age_at_publish_ms.values, 1)[0] * 60) if len(tt) > 10 else None
    first = tim.age_at_publish_ms[tt < 10].median()
    last = tim.age_at_publish_ms[tt > tt.max() - 10].median()
    callback_ms = tim.age_at_publish_ms - tim.age_at_callback_ms

    # jitter on detected frames
    det = corn[corn.detected == 1]
    C = det[[f'c{k}_{a}' for k in range(4) for a in 'uv']].values.reshape(-1, 4, 2)
    corner_rms = np.sqrt(((C - C.mean(0)) ** 2).sum(2).mean(0))
    side = np.mean(np.linalg.norm(np.roll(C, -1, 1) - C, axis=2))
    ids = det.marker_ids.fillna('').str.split().explode()
    false_ids = sorted(set(ids.dropna()) - {'0', ''})

    return {
        'profile': f'{w}x{h}@{fps}', 'width': w, 'height': h, 'nominal_fps': fps,
        'duration_s': round(float(span), 1),
        'acquisition': {'frames': int(len(info)), 'rate_hz': round((len(info) - 1) / span, 2),
                        'interval_ms': stats(1e3 * dt), 'dropped_frames': dropped},
        'detector': {'frames_processed': int(len(tim)), 'processed_fraction': round(len(tim) / len(info), 4),
                     'output_rate_hz': round((len(corn) - 1) / span, 2),
                     'success_rate': round(float(tim.detected.mean()), 4),
                     'convert_ms': stats(tim.convert_ms), 'detect_ms': stats(tim.detect_ms),
                     'callback_total_ms': stats(callback_ms),
                     'budget_used_median': round(float(callback_ms.median()) / (1e3 * period), 3)},
        'latency': {'age_at_callback_ms': stats(tim.age_at_callback_ms),
                    'age_at_publish_ms': stats(tim.age_at_publish_ms),
                    'age_trend_ms_per_min': round(slope_ms_per_min, 3) if slope_ms_per_min is not None else None,
                    'age_first10s_vs_last10s_ms': [round(float(first), 2), round(float(last), 2)]},
        'jitter': {'detected_frames': int(len(det)), 'marker_side_px': round(float(side), 1),
                   'corner_rms_px_mean': round(float(corner_rms.mean()), 4),
                   'corner_rms_px_max': round(float(corner_rms.max()), 4),
                   'corner_rms_urad': round(float(corner_rms.mean() / fx * 1e6), 2),
                   'corner_rms_relative_to_side': round(float(corner_rms.mean() / side), 6),
                   'false_marker_ids': false_ids},
        'cpu_pct_of_one_core': {'camera_node': round(float(cpu.camera_node_pct.mean()), 1),
                                'detector_node': round(float(cpu.detector_node_pct.mean()), 1),
                                'system_pct_of_all_cores': round(float(cpu.system_pct.mean()), 1),
                                'cores': ci['cpu_count']},
        'camera_info': {'size_matches_image': ci['image_size_from_image_msg'] == ci['camera_info_size'] == [w, h],
                        'encoding': ci['image_encoding'], 'fx': round(fx, 3), 'fy': round(fy, 3),
                        'cx': round(cx, 3), 'cy': round(cy, 3),
                        'principal_point_offset_px': [round(cx - (w - 1) / 2, 2), round(cy - (h - 1) / 2, 2)],
                        'hfov_deg': round(float(np.degrees(2 * np.arctan(w / 2 / fx))), 2),
                        'vfov_deg': round(float(np.degrees(2 * np.arctan(h / 2 / fy))), 2),
                        'distortion_model': ci['distortion_model'], 'D': ci['D'],
                        'P_equals_K': bool(np.allclose(np.array(ci['P']).reshape(3, 4)[:, :3], K))},
        '_series': {'t': tt, 'age': tim.age_at_publish_ms.values, 'cb': callback_ms.values,
                    'dev': (C - C.mean(0))[:, 0, :], 'cpu': cpu},
    }


res = [analyse(r) for r in RUNS]
metrics = {
    'schema_version': 1, 'subsystem': 'perception', 'experiment_id': HERE.name,
    'title': 'D435 colour profile benchmark with the shared ArUco pipeline (camera + detector, no robot)',
    'date': '2026-11-30', 'validation_level': 'hardware (camera only)', 'data_kind': 'physical',
    'runs': [{k: v for k, v in r.items() if k != '_series'} for r in res],
}
(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))
rows = []
for r in res:
    rows.append({'profile': r['profile'], 'acq_rate_hz': r['acquisition']['rate_hz'],
                 'dropped_frames': r['acquisition']['dropped_frames'],
                 'processed_fraction': r['detector']['processed_fraction'],
                 'output_rate_hz': r['detector']['output_rate_hz'], 'success_rate': r['detector']['success_rate'],
                 'detect_ms_median': r['detector']['detect_ms']['median'],
                 'callback_ms_median': r['detector']['callback_total_ms']['median'],
                 'callback_ms_p95': r['detector']['callback_total_ms']['p95'],
                 'budget_used': r['detector']['budget_used_median'],
                 'age_publish_ms_median': r['latency']['age_at_publish_ms']['median'],
                 'age_publish_ms_p95': r['latency']['age_at_publish_ms']['p95'],
                 'age_trend_ms_per_min': r['latency']['age_trend_ms_per_min'],
                 'side_px': r['jitter']['marker_side_px'], 'jitter_px': r['jitter']['corner_rms_px_mean'],
                 'jitter_urad': r['jitter']['corner_rms_urad'],
                 'cpu_camera_pct': r['cpu_pct_of_one_core']['camera_node'],
                 'cpu_detector_pct': r['cpu_pct_of_one_core']['detector_node'],
                 'hfov_deg': r['camera_info']['hfov_deg'], 'fx': r['camera_info']['fx']})
pd.DataFrame(rows).to_csv(HERE / 'summary.csv', index=False)

(HERE / 'plots').mkdir(exist_ok=True)
col = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728']
fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
for k, r in enumerate(res):
    s = r['_series']
    ax[0].plot(s['t'], s['age'], '.', ms=1.5, color=col[k], label=r['profile'])
    ax[1].plot(s['t'], s['cb'], '.', ms=1.5, color=col[k], label=r['profile'])
ax[0].set_ylabel('image age at publish [ms]'); ax[1].set_ylabel('detector callback [ms]')
ax[1].set_xlabel('time in run [s]')
for a in ax:
    a.grid(alpha=0.3); a.legend(markerscale=6, loc='upper right')
ax[0].set_title('Latency over time — no upward trend means no accumulation (PHYSICAL, D435, static cube)')
fig.tight_layout(); fig.savefig(HERE / 'plots' / 'latency_over_time.png', dpi=130); plt.close(fig)

fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for k, r in enumerate(res):
    for a, key in zip(ax, ('age', 'cb')):
        x = np.sort(r['_series'][key])
        a.plot(x, np.linspace(0, 1, len(x)), color=col[k], label=r['profile'])
    ax[1].axvline(1e3 / r['nominal_fps'], color=col[k], ls=':', lw=1)
ax[0].set_xlabel('image age at publish [ms]'); ax[1].set_xlabel('detector callback time [ms] (dotted: frame period)')
for a in ax:
    a.set_ylabel('CDF'); a.grid(alpha=0.3); a.legend()
fig.tight_layout(); fig.savefig(HERE / 'plots' / 'latency_cdf.png', dpi=130); plt.close(fig)

fig, ax = plt.subplots(1, 3, figsize=(12, 3.8))
names = [r['profile'] for r in res]
x = np.arange(len(res))
ax[0].bar(x - 0.2, [r['acquisition']['rate_hz'] for r in res], 0.4, label='camera')
ax[0].bar(x + 0.2, [r['detector']['output_rate_hz'] for r in res], 0.4, label='detector output')
ax[0].set_ylabel('rate [Hz]'); ax[0].legend()
ax[1].bar(x - 0.2, [r['cpu_pct_of_one_core']['camera_node'] for r in res], 0.4, label='camera node')
ax[1].bar(x + 0.2, [r['cpu_pct_of_one_core']['detector_node'] for r in res], 0.4, label='detector node')
ax[1].set_ylabel('CPU [% of one core]'); ax[1].legend()
ax[2].bar(x, [r['jitter']['corner_rms_urad'] for r in res], 0.5, color='#2ca02c')
ax[2].set_ylabel('corner jitter [µrad] (px / fx)')
for a in ax:
    a.set_xticks(x); a.set_xticklabels(names, fontsize=8); a.grid(axis='y', alpha=0.3)
fig.suptitle('D435 profiles with the ArUco pipeline (PHYSICAL, static cube, 60 s each)')
fig.tight_layout(); fig.savefig(HERE / 'plots' / 'rates_cpu_jitter.png', dpi=130); plt.close(fig)

fig, ax = plt.subplots(1, len(res), figsize=(4 * len(res), 3.6))
for k, (a, r) in enumerate(zip(np.atleast_1d(ax), res)):
    d = r['_series']['dev']
    a.plot(d[:, 0], d[:, 1], '.', ms=2, alpha=0.4, color=col[k])
    lim = max(0.1, np.abs(d).max() * 1.1)
    a.set_xlim(-lim, lim); a.set_ylim(lim, -lim); a.set_aspect('equal'); a.grid(alpha=0.3)
    a.set_title(f"{r['profile']}: corner 0, side {r['jitter']['marker_side_px']:.0f} px")
    a.set_xlabel('du [px]')
np.atleast_1d(ax)[0].set_ylabel('dv [px]')
fig.tight_layout(); fig.savefig(HERE / 'plots' / 'corner_scatter.png', dpi=130); plt.close(fig)
print(pd.DataFrame(rows).T.to_string())
