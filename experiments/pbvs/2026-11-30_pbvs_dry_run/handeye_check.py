"""Hand-eye consistency check from the PBVS dry run with joint states (robot moved by hand, cube still).
  python3 handeye_check.py run_handeye2
For each still robot pose: T_base_marker = FK(q) · T_tool0_cam · T_cam_marker. With correct kinematics and
hand-eye it is constant. Also a DIAGNOSTIC hand-eye estimate (cv2.calibrateHandEye on the same poses): NOT a
calibration (few poses, kinematics file not matching this robot) and never promoted to a config.
Still segments are listed below for run_handeye2 (0-22 s excluded: the cube was being repositioned while the
robot stood still, i.e. the marker moved in the image at constant q).
Writes <run>/handeye_check.json.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
for p in ('ur3e_control', 'ur3e_geometry'):
    sys.path.insert(0, str(REPO / 'ros2_ws' / 'src' / p))
import ur3e_control.core.ur3e_kinematics as K  # noqa: E402
from ur3e_geometry.transforms import angle_between, average_transforms, make_transform, quat_to_matrix  # noqa: E402

SEGMENTS = {'run_handeye2': {'A': (22.5, 64.5), 'B': (75.1, 76.8), 'C': (82.0, 94.3), 'D': (97.3, 110.3)}}

run = sys.argv[1]
src = HERE / run if (HERE / run / 'pbvs.csv').exists() else REPO / 'data' / 'pbvs' / '2026-11-30_pbvs_dry_run_runs' / run
K.load_calibration(*K.preliminary_calibration_paths())
d = pd.read_csv(src / 'pbvs.csv')
d['tr'] = d.t - d.t.iloc[0]
poses = pd.read_csv(src / 'poses.csv')
TB, TC, info = [], [], {}
for name, (a, b) in SEGMENTS[run].items():
    w = d[(d.tr >= a) & (d.tr <= b) & d.tx_mm.notna()]
    q = w[[f'q{i}' for i in range(1, 7)]].median().values
    p, R, _, _ = K.compute_ur3e_fk_base_link(list(q))
    pw = poses[(poses.stamp_s >= w.t.min()) & (poses.stamp_s <= w.t.max()) & (poses.valid == 1)]
    Tc = average_transforms([make_transform(quat_to_matrix(r[['qx', 'qy', 'qz', 'qw']].values.astype(float)),
                                            r[['tx', 'ty', 'tz']].values.astype(float)) for _, r in pw.iloc[::3].iterrows()])[0]
    TB.append(make_transform(R, p))
    TC.append(Tc)
    info[name] = dict(t_s=[a, b], q_deg=np.round(np.degrees(q), 2).tolist(), cam_marker_mm=np.round(1e3 * Tc[:3, 3], 1).tolist())


def spread(X):
    P = [TB[i] @ X @ TC[i] for i in range(len(TB))]
    M = average_transforms(P)[0]
    return dict(base_marker_mm={k: np.round(1e3 * T[:3, 3], 1).tolist() for k, T in zip(SEGMENTS[run], P)},
                max_dev_mm=round(max(1e3 * np.linalg.norm(T[:3, 3] - M[:3, 3]) for T in P), 1),
                max_rot_dev_deg=round(max(np.degrees(angle_between(T[:3, :3], M[:3, :3])) for T in P), 2))


Xp = make_transform(K.R_TOOL0_CAM_CALIB, K.T_TOOL0_CAM_CALIB)
out = dict(run=run, poses=info, kinematics='PRELIMINARY (checksum does NOT match this robot, per UR driver)',
           robot_rotation_between_poses_deg=[round(float(np.degrees(angle_between(TB[i][:3, :3], TB[j][:3, :3]))), 1)
                                             for i in range(len(TB)) for j in range(i + 1, len(TB))],
           preliminary_handeye=dict(t_mm=np.round(1e3 * Xp[:3, 3], 1).tolist(), **spread(Xp)), diagnostic_estimates={})
for name, m in (('TSAI', cv2.CALIB_HAND_EYE_TSAI), ('PARK', cv2.CALIB_HAND_EYE_PARK), ('HORAUD', cv2.CALIB_HAND_EYE_HORAUD),
                ('DANIILIDIS', cv2.CALIB_HAND_EYE_DANIILIDIS)):
    R, t = cv2.calibrateHandEye([T[:3, :3] for T in TB], [T[:3, 3] for T in TB], [T[:3, :3] for T in TC], [T[:3, 3] for T in TC], method=m)
    X = make_transform(R, t.ravel())
    out['diagnostic_estimates'][name] = dict(t_mm=np.round(1e3 * X[:3, 3], 1).tolist(),
                                             rotation_vs_preliminary_deg=round(float(np.degrees(angle_between(R, Xp[:3, :3]))), 1),
                                             yaw_about_tool_z_deg=round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 1),
                                             optical_axis_vs_tool_z_deg=round(float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), 1),
                                             **spread(X))
(HERE / run / 'handeye_check.json').write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=1))
