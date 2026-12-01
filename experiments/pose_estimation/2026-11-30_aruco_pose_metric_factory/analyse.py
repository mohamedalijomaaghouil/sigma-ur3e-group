"""Metric validation of the ArUco pose pipeline (marker 35 mm, D435 FACTORY intrinsics, static runs).
  python3 experiments/pose_estimation/2026-11-30_aruco_pose_metric_factory/analyse.py
Inputs: measurements.yaml (physical, by the operator), runs/<label>/{poses.csv, monitor/, desired.yaml}.
Outputs: metrics.json, summary.csv, plots/. Runs that are missing or not measured are skipped, never filled in.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / 'ros2_ws' / 'src'
sys.path.insert(0, str(SRC / 'ur3e_geometry'))
from ur3e_geometry.transforms import angle_between, average_transforms, make_transform, quat_to_matrix  # noqa: E402

RUNS = HERE / 'runs'
(HERE / 'plots').mkdir(exist_ok=True)
meas = yaml.safe_load((HERE / 'measurements.yaml').read_text())


def poses(df):
    return [make_transform(quat_to_matrix(r[['qx', 'qy', 'qz', 'qw']].values.astype(float)),
                           r[['tx', 'ty', 'tz']].values.astype(float)) for _, r in df.iterrows()]


def q(x, p):
    return round(float(np.percentile(x, p)), 3)


def run_stats(label):
    f = RUNS / label / 'poses.csv'
    if not f.exists():
        return None
    d = pd.read_csv(f)
    mon = RUNS / label / 'monitor' / 'camera_info_stamps.csv'
    if mon.exists():                                   # keep the monitored window only (auto exposure settled)
        info = pd.read_csv(mon)
        d = d[(d.stamp_s >= info.stamp_s.min()) & (d.stamp_s <= info.stamp_s.max())].reset_index(drop=True)
        cam_hz = (len(info) - 1) / (info.stamp_s.max() - info.stamp_s.min())
    else:
        cam_hz = None
    v = d[d.valid == 1]
    out = {'frames': int(len(d)), 'valid_pct': round(100 * len(v) / max(len(d), 1), 2),
           'camera_hz': round(cam_hz, 2) if cam_hz else None,
           'pose_hz': round((len(d) - 1) / (d.stamp_s.iloc[-1] - d.stamp_s.iloc[0]), 2) if len(d) > 1 else None,
           'processing_ms': {'median': q(d.processing_ms, 50), 'p95': q(d.processing_ms, 95)},
           'image_age_ms': {'median': q(d.image_age_ms, 50), 'p95': q(d.image_age_ms, 95)}}
    cpu = RUNS / label / 'monitor' / 'cpu.csv'
    if cpu.exists():
        c = pd.read_csv(cpu)
        out['cpu_pct_median'] = {k: round(float(c[k].median()), 1) for k in c.columns if k.endswith('_pct')}
    if len(v) < 10:
        return out, v, []
    Ts = poses(v)
    Tm, tstd, rrms = average_transforms(Ts)
    dev = np.array([np.degrees(angle_between(Tm[:3, :3], T[:3, :3])) for T in Ts])
    t = 1e3 * v[['tx', 'ty', 'tz']].values
    out.update({'t_mean_mm': np.round(Tm[:3, 3] * 1e3, 2).tolist(), 'range_mm': round(float(np.linalg.norm(Tm[:3, 3]) * 1e3), 2),
                't_std_mm': np.round(1e3 * np.asarray(tstd), 4).tolist(),
                't_p2p_mm': np.round(t.max(0) - t.min(0), 3).tolist(),
                'rot_rms_deg': round(float(np.degrees(rrms)), 4), 'rot_p95_deg': q(dev, 95),
                'tilt_deg': round(float(np.degrees(np.arccos(abs(Tm[2, 2])))), 1),   # angle marker normal vs optical axis
                'marker_side_px': round(float(v.marker_side_px.mean()), 1),
                'reproj_rms_px': q(v.rms_px, 50), 'ambiguous_pct': round(100 * float((v.ambiguous == 1).mean()), 2)})
    return out, v, Ts


metrics = {'intrinsics': 'D435 factory camera_info (camera_info_factory_640x480.yaml)', 'marker_side_m': 0.035,
           'method': 'ippe_square_lm', 'data_kind': 'physical, static, no robot', 'positions': {}, 'teach': {}}
rows = []
for label, m in meas['positions'].items():
    r = run_stats(label)
    if r is None:
        continue
    s = r[0]
    s['measured_mm'] = m.get('measured_mm')
    metrics['positions'][label] = s
    rows.append({'run': label, **{k: v for k, v in s.items() if not isinstance(v, (dict, list))},
                 **{f't_std_{a}_mm': s.get('t_std_mm', [None] * 3)[i] for i, a in enumerate('xyz')},
                 **{f't_mean_{a}_mm': s.get('t_mean_mm', [None] * 3)[i] for i, a in enumerate('xyz')}})

# estimated vs measured distance: z of the marker centre along the optical axis
P = [(s['measured_mm'], s['t_mean_mm'][2], k) for k, s in metrics['positions'].items()
     if s.get('measured_mm') is not None and 't_mean_mm' in s]
if len(P) >= 2:
    x, y = np.array([p[0] for p in P], float), np.array([p[1] for p in P], float)
    a, b = np.polyfit(x, y, 1)
    res = y - (a * x + b)
    metrics['distance_fit'] = {'model': 'z_est = scale * measured + offset', 'scale': round(float(a), 5),
                               'scale_error_pct': round(100 * (a - 1), 3), 'offset_mm': round(float(b), 2),
                               'residual_max_mm': round(float(np.abs(res).max()), 2),
                               'raw_difference_mm': {p[2]: round(p[1] - p[0], 2) for p in P}}
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    ax[0].plot(x, y, 'o', label='estimated z')
    xx = np.linspace(0, x.max() * 1.1, 2)
    ax[0].plot(xx, xx, 'k:', lw=1, label='ideal (y = x)')
    ax[0].plot(xx, a * xx + b, 'C1-', lw=1, label=f'fit: scale {a:.4f}, offset {b:.1f} mm')
    ax[0].set(xlabel='measured (tape, front glass) [mm]', ylabel='estimated z [mm]', title='Distance')
    ax[0].legend(fontsize=8)
    ax[1].bar([p[2] for p in P], y - x, color='C0', label='estimated − measured')
    ax[1].plot([p[2] for p in P], res, 'C1o', label='residual after fit')
    ax[1].axhline(0, color='k', lw=0.8)
    ax[1].set(ylabel='[mm]', title='Distance error')
    ax[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(HERE / 'plots' / 'distance_estimated_vs_measured.png', dpi=130)

# jitter vs distance
J = [(s['range_mm'], s, k) for k, s in metrics['positions'].items() if 't_std_mm' in s]
if J:
    J.sort(key=lambda p: p[0])
    r = np.array([p[0] for p in J]) / 10
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for i, a in enumerate('xyz'):
        ax[0].plot(r, [p[1]['t_std_mm'][i] for p in J], 'o-', label=f'{a} std')
    ax[0].set(xlabel='distance [cm]', ylabel='translation std [mm]', title='Translation jitter (static, 60 Hz, raw)')
    ax[0].legend(fontsize=8)
    ax[1].plot(r, [p[1]['rot_rms_deg'] for p in J], 'o-', label='RMS')
    ax[1].plot(r, [p[1]['rot_p95_deg'] for p in J], 's--', label='p95')
    ax[1].set(xlabel='distance [cm]', ylabel='[deg]', title='Rotation jitter')
    ax[1].legend(fontsize=8)
    for p, rr in zip(J, r):
        ax[1].annotate(f"{p[1]['marker_side_px']:.0f} px", (rr, p[1]['rot_rms_deg']), fontsize=7, xytext=(3, 3),
                       textcoords='offset points')
    fig.tight_layout()
    fig.savefig(HERE / 'plots' / 'jitter_vs_distance.png', dpi=130)

# teach mode: taught pose, then checks against it
tch = meas.get('teach', {})
des_file = RUNS / str(tch.get('taught_in')) / 'desired.yaml'
if des_file.exists():
    des = yaml.safe_load(des_file.read_text())
    Td = make_transform(quat_to_matrix(des['T_camdes_marker']['quaternion_xyzw']), des['T_camdes_marker']['translation_m'])
    metrics['teach']['taught'] = {'run': tch['taught_in'], 'samples': des['teach']['samples'],
                                  't_mm': np.round(1e3 * Td[:3, 3], 2).tolist(),
                                  'translation_std_mm': np.round(1e3 * np.array(des['teach']['translation_std_m']), 3).tolist(),
                                  'rotation_rms_deg': round(des['teach']['rotation_rms_deg'], 3),
                                  'marker_side_m': des['target']['marker_side_m']}
    fig, ax = plt.subplots(figsize=(7, 4))
    for label, c in (tch.get('checks') or {}).items():
        r = run_stats(label)
        if r is None or not r[2]:
            continue
        _, v, Ts = r
        mo = np.array([1e3 * np.linalg.norm(T[:3, 3] - Td[:3, 3]) for T in Ts])
        ro = np.array([np.degrees(angle_between(T[:3, :3], Td[:3, :3])) for T in Ts])
        exp = c.get('expected_offset_mm')
        metrics['teach'][label] = {'expected_offset_mm': exp, 'marker_offset_mm': {'median': q(mo, 50), 'p95': q(mo, 95)},
                                   'rotation_diff_deg': {'median': q(ro, 50), 'p95': q(ro, 95)},
                                   'error_mm': round(float(np.median(mo) - exp), 2) if exp is not None else None}
        ax.plot(v.stamp_s.values - v.stamp_s.values[0], mo, lw=0.8, label=f'{label} (expected {exp} mm)')
    ax.set(xlabel='time [s]', ylabel='|t − t*| [mm]', title='Marker offset from the taught desired pose')
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(HERE / 'plots' / 'teach_checks.png', dpi=130)

(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=2))
if rows:
    pd.DataFrame(rows).to_csv(HERE / 'summary.csv', index=False)
print(json.dumps(metrics, indent=1))
