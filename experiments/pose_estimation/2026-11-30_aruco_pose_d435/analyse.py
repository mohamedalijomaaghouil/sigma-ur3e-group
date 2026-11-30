"""Analyse the D435 pose sessions (PHYSICAL, static cube, no ground truth; UNIT marker: translations
in marker sides because the real side is not measured yet).
  python3 experiments/pose_estimation/2026-11-30_aruco_pose_d435/analyse.py
Inputs: static_60hz/{poses.csv, monitor/}, teach_run/poses.csv, desired/*.yaml. Outputs: metrics.json, plots/.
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
for p in ('ur3e_pose_estimation', 'ur3e_geometry', 'ur3e_perception', 'ur3e_camera'):
    sys.path.insert(0, str(SRC / p))
from ur3e_geometry.transforms import angle_between, average_transforms, make_transform, quat_to_matrix  # noqa: E402
from ur3e_pose_estimation.core.filters import make_filter  # noqa: E402

(HERE / 'plots').mkdir(exist_ok=True)


def poses(df, prefix=''):
    return [make_transform(quat_to_matrix(r[[prefix + 'qx', prefix + 'qy', prefix + 'qz', prefix + 'qw']].values.astype(float)),
                           r[[prefix + 'tx', prefix + 'ty', prefix + 'tz']].values.astype(float)) for _, r in df.iterrows()]


def jitter(Ts):
    Tm, tstd, rrms = average_transforms(Ts)
    dev = np.array([np.degrees(angle_between(Tm[:3, :3], T[:3, :3])) for T in Ts])
    return Tm, tstd, float(np.degrees(rrms)), dev


def stats(x):
    x = np.asarray(x, float)
    return {'median': round(float(np.median(x)), 3), 'p95': round(float(np.percentile(x, 95)), 3), 'max': round(float(x.max()), 3)}


d = pd.read_csv(HERE / 'static_60hz' / 'poses.csv')
info = pd.read_csv(HERE / 'static_60hz' / 'monitor' / 'camera_info_stamps.csv')
cpu = pd.read_csv(HERE / 'static_60hz' / 'monitor' / 'cpu.csv')
t0, t1 = info.stamp_s.min(), info.stamp_s.max()
d = d[(d.stamp_s >= t0) & (d.stamp_s <= t1)].reset_index(drop=True)
dt = np.diff(np.sort(info.stamp_s.values))
period = np.median(dt)
v = d[d.valid == 1]
T_ippe = poses(v)
T_iter = poses(v, 'cmp_')
Tm_i, tstd_i, rrms_i, dev_i = jitter(T_ippe)
Tm_t, tstd_t, rrms_t, dev_t = jitter(T_iter)
consec = np.array([np.degrees(angle_between(a[:3, :3], b[:3, :3])) for a, b in zip(T_ippe[:-1], T_ippe[1:])])
tt = d.stamp_s.values - t0
slope = float(np.polyfit(tt, d.image_age_ms.values, 1)[0] * 60)

# filters on the real raw IPPE sequence
filt = []
for name, kw in [('none', {}), ('ema', {'alpha': 0.3}), ('window', {'n': 5}),
                 ('one_euro', {'min_cutoff_hz': 1.0, 'beta_t': 50.0, 'beta_r': 5.0})]:
    f = make_filter(name, **kw)
    out = [f.update(T, s) for T, s in zip(T_ippe, v.stamp_s.values)][60:]
    _, ts, rr, _ = jitter(out)
    filt.append({'filter': name, 'params': kw, 'translation_std_sides': [round(float(x), 6) for x in ts],
                 'rotation_rms_deg': round(rr, 4),
                 'expected_lag_ms': {'none': 0, 'ema': round((1 - 0.3) / 0.3 * 1e3 * period, 1),
                                     'window': round(2 * 1e3 * period, 1), 'one_euro': None}[name]})

# teach run: poses after the desired pose was saved
des_file = sorted((HERE / 'desired').glob('*.yaml'))[-1]
des = yaml.safe_load(des_file.read_text())
Td = make_transform(quat_to_matrix(des['T_camdes_marker']['quaternion_xyzw']), des['T_camdes_marker']['translation_m'])
tr = pd.read_csv(HERE / 'teach_run' / 'poses.csv')
tr = tr[(tr.valid == 1) & (tr.stamp_s > des['teach']['stamp_last'])]
Ta = poses(tr)
mo = np.array([np.linalg.norm(T[:3, 3] - Td[:3, 3]) for T in Ta])
ro = np.array([np.degrees(angle_between(T[:3, :3], Td[:3, :3])) for T in Ta])
cam_off = np.array([np.linalg.norm((T @ np.linalg.inv(Td))[:3, 3]) for T in Ta])

metrics = {
    'schema_version': 1, 'subsystem': 'pose_estimation', 'experiment_id': HERE.name, 'data_kind': 'physical',
    'validation_level': 'hardware (camera only, no robot)', 'date': '2026-11-30',
    'units_note': 'marker_side_m = 1.0 (UNIT marker): translations are in MARKER SIDES; real side TO MEASURE',
    'acquisition': {'frames': int(len(info)), 'rate_hz': round((len(info) - 1) / (t1 - t0), 2),
                    'dropped_frames': int(sum(max(0, round(x / period) - 1) for x in dt if x > 1.5 * period))},
    'pipeline': {'frames_processed': int(len(d)), 'processed_fraction': round(len(d) / len(info), 4),
                 'valid_rate': round(float(d.valid.mean()), 4),
                 'reasons': d.reasons.fillna('').value_counts().to_dict(),
                 'warnings': d.warnings.fillna('').value_counts().to_dict(),
                 'processing_ms': stats(d.processing_ms), 'convert_ms': stats(d.convert_ms),
                 'image_age_at_callback_ms': stats(d.receive_age_ms), 'image_age_at_estimate_ms': stats(d.image_age_ms),
                 'age_trend_ms_per_min': round(slope, 3),
                 'cpu_pct_one_core': {'camera': round(float(cpu.camera_node_pct.mean()), 1),
                                      'pose_node': round(float(cpu.detector_node_pct.mean()), 1)}},
    'geometry': {'distance_sides': round(float(np.linalg.norm(Tm_i[:3, 3])), 3),
                 'marker_side_px': stats(v.marker_side_px),
                 'viewing_angle_deg': round(float(np.degrees(np.arccos(abs(Tm_i[:3, 2] @ (-Tm_i[:3, 3] / np.linalg.norm(Tm_i[:3, 3])))))), 2)},
    'static_jitter': {
        'ippe_square': {'translation_std_sides': [round(float(x), 6) for x in tstd_i], 'rotation_rms_deg': round(rrms_i, 4),
                        'rotation_p95_deg': round(float(np.percentile(dev_i, 95)), 4)},
        'iterative': {'translation_std_sides': [round(float(x), 6) for x in tstd_t], 'rotation_rms_deg': round(rrms_t, 4),
                      'rotation_p95_deg': round(float(np.percentile(dev_t, 95)), 4)},
        'mean_pose_difference_ippe_vs_iterative': {
            'translation_sides': round(float(np.linalg.norm(Tm_i[:3, 3] - Tm_t[:3, 3])), 6),
            'rotation_deg': round(float(np.degrees(angle_between(Tm_i[:3, :3], Tm_t[:3, :3]))), 4)}},
    'ambiguity': {'flagged_fraction': round(float(v.ambiguous.mean()), 4),
                  'ratio': stats(v.ambiguity_ratio), 'candidate_angle_deg': stats(v.ambiguity_angle_deg),
                  'consecutive_rotation_change_deg': stats(consec),
                  'chosen_by': v.chosen_by.value_counts().to_dict()},
    'reprojection_rms_px': stats(v.rms_px), 'edge_support': stats(v.edge_support),
    'filters_on_real_static_sequence': filt,
    'teach': {'file': des_file.name, 'samples': des['teach']['samples'],
              'rotation_rms_deg': round(des['teach']['rotation_rms_deg'], 4),
              'drift_translation_sides': round(des['teach']['translation_drift_m'], 6),
              'drift_rotation_deg': round(des['teach']['rotation_drift_deg'], 4),
              'after_teach_frames': int(len(Ta)),
              'marker_offset_sides': stats(mo), 'rotation_difference_deg': stats(ro), 'camera_offset_sides': stats(cam_off)},
}
(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))

fig, ax = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
ts = v.stamp_s.values - t0
for k, ax_ in enumerate(('x', 'y', 'z')):
    pass
ax[0].plot(ts, [T[2, 3] for T in T_ippe], '.', ms=1.5, label='IPPE_SQUARE (chosen)')
ax[0].plot(ts, [T[2, 3] for T in T_iter], '.', ms=1.5, label='ITERATIVE')
ax[0].set_ylabel('z [marker sides]')
ax[0].legend(markerscale=6, fontsize=8)
ax[1].plot(ts, dev_i, '.', ms=1.5, label='IPPE_SQUARE')
ax[1].plot(ts, dev_t, '.', ms=1.5, label='ITERATIVE')
ax[1].set_ylabel('rotation from mean [deg]')
ax[1].legend(markerscale=6, fontsize=8)
ax[2].plot(tt, d.image_age_ms, '.', ms=1.5, label='image age at estimate')
ax[2].plot(tt, d.processing_ms, '.', ms=1.5, label='processing (detect + pose)')
ax[2].set_ylabel('[ms]')
ax[2].set_xlabel('time [s]')
ax[2].legend(markerscale=6, fontsize=8)
for a in ax:
    a.grid(alpha=0.3)
fig.suptitle('D435 640x480@60, static cube — PHYSICAL, no ground truth; translation in marker sides (size not measured)',
             fontsize=10)
fig.tight_layout()
fig.savefig(HERE / 'plots' / 'static_timeseries.png', dpi=130)
plt.close(fig)

fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
ax[0].hist(v.ambiguity_ratio, bins=60, color='#1f77b4')
ax[0].axvline(2.0, color='k', ls='--', lw=1)
ax[0].set_xlabel('IPPE ambiguity ratio rms_alt / rms_best (dashed: threshold)')
ax[1].hist(v.ambiguity_angle_deg, bins=60, color='#ff7f0e')
ax[1].axvline(10.0, color='k', ls='--', lw=1)
ax[1].set_xlabel('angle between the two IPPE candidates [deg] (dashed: tolerance)')
ax[2].hist(v.rms_px, bins=60, color='#2ca02c')
ax[2].set_xlabel('reprojection RMS of the chosen pose [px]')
for a in ax:
    a.grid(alpha=0.3)
fig.suptitle('Planar ambiguity on the real cube, almost face-on view (PHYSICAL)', fontsize=10)
fig.tight_layout()
fig.savefig(HERE / 'plots' / 'ambiguity_physical.png', dpi=130)
plt.close(fig)
print(json.dumps({k: metrics[k] for k in ('acquisition', 'pipeline', 'geometry', 'static_jitter', 'ambiguity')}, indent=1))
print(json.dumps(metrics['filters_on_real_static_sequence'], indent=0))
print(json.dumps(metrics['teach'], indent=1))
