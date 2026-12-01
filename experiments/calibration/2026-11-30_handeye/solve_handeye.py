"""Solve the eye-in-hand calibration T_tool0_cam from samples.json (capture_handeye.py).
  python3 solve_handeye.py [--samples 1-13] [--tag name]     (1-based selection; outputs suffixed with _<tag>)
Primary: OpenCV calibrateHandEye (TSAI, PARK, HORAUD, ANDREFF, DANIILIDIS) + a joint nonlinear refinement of
(X = T_tool0_cam, Z = T_base_marker) minimising |FK_i X C_i − Z| (translation [m] + rotation [rad] x 0.1 m).
Validation: (1) consistency: spread of T_base_marker_i = FK_i X C_i over all samples; (2) leave-one-out:
X estimated without sample i predicts T_base_marker_i vs the mean of the others.
FK uses OUR robot's kinematic calibration (ur_calibration, 30/11/2026). Output is a CANDIDATE: not promoted.
Writes handeye_result.yaml, metrics.json, residuals.png.
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
for p in ('ur3e_control', 'ur3e_geometry'):
    sys.path.insert(0, str(REPO / 'ros2_ws' / 'src' / p))
import ur3e_control.core.ur3e_kinematics as K  # noqa: E402
from ur3e_geometry.transforms import (angle_between, average_transforms, make_transform, matrix_to_quat,  # noqa: E402
                                      matrix_to_rotvec, rotvec_to_matrix)

KIN = REPO / 'experiments/calibration/2026-11-30_ur_kinematics/ur3e_192.168.1.102_calibration.yaml'
K.load_calibration(str(KIN), K.preliminary_calibration_paths()[1])
import argparse  # noqa: E402
ap = argparse.ArgumentParser()
ap.add_argument('--samples', default='')
ap.add_argument('--tag', default='')
A = ap.parse_args()
samples = json.loads((HERE / 'samples.json').read_text())
if A.samples:
    sel = []
    for part in A.samples.split(','):
        a, _, b = part.partition('-')
        sel += list(range(int(a), int(b or a) + 1))
    samples = [samples[i - 1] for i in sel]
SUF = f'_{A.tag}' if A.tag else ''
TB = []
for s in samples:
    p, R, _, _ = K.compute_ur3e_fk_base_link(s['q_rad'])
    TB.append(make_transform(R, p))
TC = [np.array(s['T_cam_marker']) for s in samples]
n = len(samples)
METHODS = {'TSAI': cv2.CALIB_HAND_EYE_TSAI, 'PARK': cv2.CALIB_HAND_EYE_PARK, 'HORAUD': cv2.CALIB_HAND_EYE_HORAUD,
           'ANDREFF': cv2.CALIB_HAND_EYE_ANDREFF, 'DANIILIDIS': cv2.CALIB_HAND_EYE_DANIILIDIS}
L_ROT = 0.1   # metres per radian in the refinement cost


def cv_solve(idx, method):
    R, t = cv2.calibrateHandEye([TB[i][:3, :3] for i in idx], [TB[i][:3, 3] for i in idx],
                                [TC[i][:3, :3] for i in idx], [TC[i][:3, 3] for i in idx], method=method)
    return make_transform(R, t.ravel())


def refine(idx, X0):
    Z0 = average_transforms([TB[i] @ X0 @ TC[i] for i in idx])[0]
    x0 = np.r_[matrix_to_rotvec(X0[:3, :3]), X0[:3, 3], matrix_to_rotvec(Z0[:3, :3]), Z0[:3, 3]]

    def unpack(x):
        return make_transform(rotvec_to_matrix(x[:3]), x[3:6]), make_transform(rotvec_to_matrix(x[6:9]), x[9:12])

    def res(x):
        X, Z = unpack(x)
        r = []
        for i in idx:
            E = np.linalg.inv(Z) @ TB[i] @ X @ TC[i]
            r += list(E[:3, 3]) + list(L_ROT * matrix_to_rotvec(E[:3, :3]))
        return r
    return unpack(least_squares(res, x0, loss='soft_l1', f_scale=0.003).x)[0]


def spread(X, idx):
    P = [TB[i] @ X @ TC[i] for i in idx]
    M = average_transforms(P)[0]
    dt = np.array([1e3 * np.linalg.norm(T[:3, 3] - M[:3, 3]) for T in P])
    dr = np.array([math.degrees(angle_between(T[:3, :3], M[:3, :3])) for T in P])
    return dt, dr


def loo(solver):
    et, er = [], []
    for i in range(n):
        idx = [j for j in range(n) if j != i]
        X = solver(idx)
        M = average_transforms([TB[j] @ X @ TC[j] for j in idx])[0]
        Ti = TB[i] @ X @ TC[i]
        et.append(1e3 * np.linalg.norm(Ti[:3, 3] - M[:3, 3]))
        er.append(math.degrees(angle_between(Ti[:3, :3], M[:3, :3])))
    return np.array(et), np.array(er)


def summary(X, idx_all):
    dt, dr = spread(X, idx_all)
    return dict(t_mm=np.round(1e3 * X[:3, 3], 2).tolist(), quat_xyzw=np.round(matrix_to_quat(X[:3, :3]), 6).tolist(),
                yaw_about_tool_z_deg=round(math.degrees(math.atan2(X[1, 0], X[0, 0])), 2),
                optical_axis_vs_tool_z_deg=round(math.degrees(math.acos(min(1.0, X[2, 2]))), 2),
                spread_rms_mm=round(float(np.sqrt((dt ** 2).mean())), 2), spread_max_mm=round(float(dt.max()), 2),
                spread_rms_deg=round(float(np.sqrt((dr ** 2).mean())), 3), spread_max_deg=round(float(dr.max()), 3))


if n < 6:
    sys.exit(f'only {n} samples; need >= 6 (12-15 recommended)')
idx_all = list(range(n))
rot_pairs = [math.degrees(angle_between(TB[i][:3, :3], TB[j][:3, :3])) for i in range(n) for j in range(i + 1, n)]
out = dict(samples=n, selection=A.samples or 'all', kinematics=str(KIN.relative_to(REPO)),
           robot_rotation_between_samples_deg=dict(min=round(min(rot_pairs), 1), median=round(float(np.median(rot_pairs)), 1),
                                                   max=round(max(rot_pairs), 1)),
           marker_distance_mm=[round(1e3 * np.linalg.norm(T[:3, 3])) for T in TC], methods={})
Xs = {}
for name, m in METHODS.items():
    Xs[name] = cv_solve(idx_all, m)
    et, er = loo(lambda idx, m=m: cv_solve(idx, m))
    out['methods'][name] = dict(**summary(Xs[name], idx_all), loo_rms_mm=round(float(np.sqrt((et ** 2).mean())), 2),
                                loo_max_mm=round(float(et.max()), 2), loo_rms_deg=round(float(np.sqrt((er ** 2).mean())), 3))
best_cv = min(out['methods'], key=lambda k: out['methods'][k]['loo_rms_mm'])
Xs['REFINED'] = refine(idx_all, Xs[best_cv])
et, er = loo(lambda idx: refine(idx, cv_solve(idx, METHODS[best_cv])))
out['methods']['REFINED'] = dict(**summary(Xs['REFINED'], idx_all), init=best_cv,
                                 loo_rms_mm=round(float(np.sqrt((et ** 2).mean())), 2), loo_max_mm=round(float(et.max()), 2),
                                 loo_rms_deg=round(float(np.sqrt((er ** 2).mean())), 3))
chosen = min(out['methods'], key=lambda k: out['methods'][k]['loo_rms_mm'])
out['chosen'] = chosen
Xp = make_transform(K.R_TOOL0_CAM_CALIB, K.T_TOOL0_CAM_CALIB)
out['preliminary_file'] = summary(Xp, idx_all)
out['chosen_vs_preliminary_deg'] = round(math.degrees(angle_between(Xs[chosen][:3, :3], Xp[:3, :3])), 1)
dt, dr = spread(Xs[chosen], idx_all)
out['per_sample_residual'] = [dict(i=i + 1, mm=round(float(a), 2), deg=round(float(b), 3)) for i, (a, b) in enumerate(zip(dt, dr))]
(HERE / f'metrics{SUF}.json').write_text(json.dumps(out, indent=1))

X = Xs[chosen]
q = matrix_to_quat(X[:3, :3])
result = {'status': 'CANDIDATE (not promoted; review metrics.json before use)',
          'date': '2026-11-30', 'method': chosen, 'samples': n, 'kinematics': out['kinematics'],
          'parameters': {'calibration_type': 'eye_in_hand', 'robot_base_frame': 'base_link', 'robot_effector_frame': 'tool0',
                         'tracking_base_frame': 'camera_color_optical_frame', 'tracking_marker_frame': 'aruco_marker'},
          'transform': {'translation': dict(zip('xyz', map(float, X[:3, 3]))), 'rotation': dict(zip('xyzw', map(float, q)))},
          'validation': {k: out['methods'][chosen][k] for k in ('spread_rms_mm', 'spread_max_mm', 'spread_rms_deg',
                                                                 'spread_max_deg', 'loo_rms_mm', 'loo_max_mm', 'loo_rms_deg')}}
(HERE / f'handeye_result{SUF}.yaml').write_text(yaml.safe_dump(result, sort_keys=False))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
for name, Xm in Xs.items():
    a, b = spread(Xm, idx_all)
    ax[0].plot(range(1, n + 1), a, 'o-' if name == chosen else '.--', label=name, lw=2 if name == chosen else 0.8)
    ax[1].plot(range(1, n + 1), b, 'o-' if name == chosen else '.--', label=name, lw=2 if name == chosen else 0.8)
ax[0].set(xlabel='sample', ylabel='|T_base_marker − mean| [mm]', title='Consistency (translation)')
ax[1].set(xlabel='sample', ylabel='[deg]', title='Consistency (rotation)')
for x in ax:
    x.grid(alpha=0.3)
    x.legend(fontsize=7)
fig.tight_layout()
fig.savefig(HERE / f'residuals{SUF}.png', dpi=120)
print(json.dumps({k: v for k, v in out.items() if k != 'per_sample_residual'}, indent=1))
