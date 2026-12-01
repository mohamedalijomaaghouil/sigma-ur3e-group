"""Quick functional verdict for one quick_check.sh run (ROS 2 sourced for the bag).
  python3 analyse.py run_1
Checks: metric pose valid while still; response direction to the marker's motion in the image (camera optical
frame: x right, y down, z forward: marker right in the image -> tx +, down -> ty +, closer -> tz -); teach; target loss (no pose published,
status still published); recovery; offset to the taught pose on return. Writes run_*/check.json and run_*/timeline.png.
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
sys.path.insert(0, str(HERE.parents[2] / 'ros2_ws' / 'src' / 'ur3e_geometry'))
from ur3e_geometry.transforms import angle_between, average_transforms, make_transform, quat_to_matrix  # noqa: E402

RUN = HERE / sys.argv[1]
d = pd.read_csv(RUN / 'poses.csv')
ph = pd.read_csv(RUN / 'phases.csv')
bounds = {r.phase: (r.t_start_s, ph.t_start_s.iloc[i + 1]) for i, r in ph.iterrows() if r.phase != 'end'}
T = lambda r: make_transform(quat_to_matrix(r[['qx', 'qy', 'qz', 'qw']].values.astype(float)),  # noqa: E731
                             r[['tx', 'ty', 'tz']].values.astype(float))


def window(name, last_s=None, skip_s=0.0):
    a, b = bounds[name]
    a = b - last_s if last_s else a + skip_s
    return d[(d.stamp_s >= a) & (d.stamp_s < b)]


def mean_pose(w):
    v = w[w.valid == 1]
    return (average_transforms([T(r) for _, r in v.iterrows()])[0], len(v) / max(len(w), 1)) if len(v) >= 5 else (None, 0.0)


out = {'run': RUN.name, 'frames': int(len(d)), 'valid_pct_all': round(100 * float((d.valid == 1).mean()), 1),
       'pose_hz': round((len(d) - 1) / (d.stamp_s.iloc[-1] - d.stamp_s.iloc[0]), 1),
       'processing_ms_median': round(float(d.processing_ms.median()), 2), 'checks': {}}
C = out['checks']
Tref, fv = mean_pose(window('still', last_s=2.5)) if 'still' in bounds else (None, 0.0)
C['still'] = {'valid_pct': round(100 * fv, 1), 'pass': Tref is not None and fv > 0.95}
if Tref is not None:
    C['still']['t_mm'] = np.round(1e3 * Tref[:3, 3], 1).tolist()
    C['still']['distance_mm'] = round(1e3 * float(np.linalg.norm(Tref[:3, 3])), 1)

# expected change of the marker position in the camera frame [axis, sign]; turn: rotation only
expect = {'closer': (2, -1), 'right': (0, +1), 'down': (1, +1), 'turn': None}
for name, e in expect.items():
    if name not in bounds:
        continue
    Tp, fv = mean_pose(window(name, last_s=2.0))
    if Tp is None or Tref is None:
        C[name] = {'valid_pct': round(100 * fv, 1), 'pass': False, 'note': 'no valid pose in the hold window'}
        continue
    dt = 1e3 * (Tp[:3, 3] - Tref[:3, 3])
    rot = float(np.degrees(angle_between(Tp[:3, :3], Tref[:3, :3])))
    ok = (rot > 15.0) if e is None else bool(np.sign(dt[e[0]]) == e[1] and abs(dt[e[0]]) > 30
                                            and abs(dt[e[0]]) == np.abs(dt).max())
    C[name] = {'delta_t_mm': np.round(dt, 1).tolist(), 'rotation_deg': round(rot, 1), 'valid_pct': round(100 * fv, 1),
               'expected': 'rotation > 15 deg' if e is None else f"{'xyz'[e[0]]} {'+' if e[1] > 0 else '-'} (dominant, > 30 mm)",
               'pass': ok}

des = yaml.safe_load((RUN / 'desired.yaml').read_text()) if (RUN / 'desired.yaml').exists() else None
C['teach'] = {'saved': des is not None, 'pass': des is not None}
if des:
    Td = make_transform(quat_to_matrix(des['T_camdes_marker']['quaternion_xyzw']), des['T_camdes_marker']['translation_m'])
    C['teach'].update(samples=des['teach']['samples'], marker_side_m=des['target']['marker_side_m'],
                      t_mm=np.round(1e3 * Td[:3, 3], 1).tolist(),
                      translation_std_mm=np.round(1e3 * np.array(des['teach']['translation_std_m']), 3).tolist(),
                      rotation_rms_deg=round(des['teach']['rotation_rms_deg'], 3))

# target loss: bag messages inside the covered window (skip the first second: hand coming in)
from rclpy.serialization import deserialize_message  # noqa: E402
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
rd = SequentialReader()
rd.open(StorageOptions(uri=str(RUN / 'bag'), storage_id='sqlite3'), ConverterOptions('', ''))
pose_st, stat = [], []
while rd.has_next():
    topic, data, _ = rd.read_next()
    if topic == '/perception/aruco/marker_pose':
        h = deserialize_message(data, PoseStamped).header
        pose_st.append(h.stamp.sec + 1e-9 * h.stamp.nanosec)
    elif topic == '/perception/aruco/pose_status':
        m = deserialize_message(data, DiagnosticArray)
        kv = {k.key: k.value for k in m.status[0].values}
        stat.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, kv.get('valid'), kv.get('target_status'),
                     kv.get('desired_marker_offset_m')))
pose_st, sdf = np.array(pose_st), pd.DataFrame(stat, columns=['stamp_s', 'valid', 'target_status', 'des_off_m'])
a, b = bounds.get('lost', (np.inf, np.inf))
a += 1.0
wl = d[(d.stamp_s >= a) & (d.stamp_s < b)]
n_pose = int(((pose_st >= a) & (pose_st < b)).sum())
n_stat = int(((sdf.stamp_s >= a) & (sdf.stamp_s < b)).sum())
C['target_loss'] = {'frames': int(len(wl)), 'valid_pct': round(100 * float((wl.valid == 1).mean()), 1) if len(wl) else None,
                    'reasons': wl.reasons.fillna('').value_counts().head(3).to_dict(),
                    'poses_published': n_pose, 'status_published': n_stat,
                    'pass': len(wl) > 0 and n_pose == 0 and n_stat >= 0.9 * len(wl) and (wl.valid == 0).all()}

# recovery: first valid frame after the uncover prompt, then offset to the taught pose at the end
r0 = bounds.get('recover', (np.inf,))[0]
wr = d[d.stamp_s >= r0]
first = wr[wr.valid == 1].stamp_s.min() if (wr.valid == 1).any() else None
Tend, fv = mean_pose(window('recover', last_s=2.0)) if 'recover' in bounds else (None, 0.0)
C['recovery'] = {'first_valid_after_prompt_s': round(float(first - r0), 2) if first is not None else None,
                 'valid_pct_last_2s': round(100 * fv, 1),
                 'status_reports_desired_offset': bool(sdf.des_off_m.notna().any()),
                 'pass': first is not None and fv > 0.95}
if des and Tend is not None:
    C['recovery'].update(offset_to_desired_mm=round(1e3 * float(np.linalg.norm(Tend[:3, 3] - Td[:3, 3])), 1),
                         rotation_to_desired_deg=round(float(np.degrees(angle_between(Tend[:3, :3], Td[:3, :3]))), 1),
                         note='cube put back by hand: a few mm to tens of mm expected; this checks the desired-pose comparison, not accuracy')
out['all_pass'] = all(c['pass'] for c in C.values())

fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
t0 = ph.t_start_s.iloc[0]
v = d[d.valid == 1]
for i, a_ in enumerate('xyz'):
    ax[0].plot(v.stamp_s - t0, 1e3 * v['t' + a_], '.', ms=2, label=a_)
ax[0].set(ylabel='marker position [mm]', title=f'{RUN.name}: metric pose (35 mm marker, factory intrinsics), camera on the flange, cube moved')
ax[0].legend(markerscale=5, fontsize=8)
ax[1].plot(d.stamp_s - t0, d.valid, 'k.', ms=2)
ax[1].vlines(pose_st - t0, 1.1, 1.3, color='C2', lw=0.3)
ax[1].set(ylabel='valid (dots) / published (green)', xlabel='time [s]', ylim=(-0.2, 1.4))
for i, r in ph.iterrows():
    for x in ax:
        x.axvline(r.t_start_s - t0, color='0.7', lw=0.8)
    if r.phase != 'end' and len(v):
        ax[0].text(r.t_start_s - t0 + 0.1, ax[0].get_ylim()[1], r.phase, fontsize=7, va='top')
fig.tight_layout()
fig.savefig(RUN / 'timeline.png', dpi=120)
(RUN / 'check.json').write_text(json.dumps(out, indent=2, default=lambda o: o.item() if hasattr(o, 'item') else str(o)))
print((RUN / 'check.json').read_text())
