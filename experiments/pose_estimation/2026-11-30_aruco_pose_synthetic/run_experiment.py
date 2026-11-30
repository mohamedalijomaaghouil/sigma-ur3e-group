"""Synthetic ground-truth validation of the ArUco pose pipeline (SYNTHETIC DATA ONLY).

Synthetic camera 640x480, f = 600 px, no distortion; synthetic marker side 0.05 m (NOT our cube).
Images are rendered with exact ground truth (ur3e_perception.core.synthetic), then processed by the
real pipeline: ArUco detection + edge support -> PnP -> checks.

  python3 experiments/pose_estimation/2026-11-30_aruco_pose_synthetic/run_experiment.py

Outputs next to this file: accuracy.csv, ambiguity_map.csv, occlusion.csv, sequence.csv, filters.csv,
timing.csv, metrics.json, plots/*.png, examples/*.jpg.
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / 'ros2_ws' / 'src'
for p in ('ur3e_pose_estimation', 'ur3e_perception', 'ur3e_geometry', 'ur3e_camera'):
    sys.path.insert(0, str(SRC / p))

from ur3e_camera.core.camera_info_io import CameraIntrinsics  # noqa: E402
from ur3e_geometry.transforms import angle_between, make_transform, rotvec_to_matrix  # noqa: E402
from ur3e_perception.core import synthetic as S  # noqa: E402
from ur3e_perception.core.aruco import LABEL, ArucoMarkerDetector  # noqa: E402
from ur3e_perception.core.detection import TargetMonitor  # noqa: E402
from ur3e_pose_estimation.core import pnp  # noqa: E402
from ur3e_pose_estimation.core.desired import DesiredPose  # noqa: E402
from ur3e_pose_estimation.core.estimator import MarkerPoseEstimator  # noqa: E402
from ur3e_pose_estimation.core.filters import make_filter  # noqa: E402
from ur3e_pose_estimation.core.intrinsics import camera_for_pnp  # noqa: E402
from ur3e_pose_estimation.core.marker_model import MarkerModel  # noqa: E402
from ur3e_pose_estimation.core.validity import PoseCheckConfig  # noqa: E402
from ur3e_pose_estimation.core.visualization import draw_pose  # noqa: E402

CFG = yaml.safe_load((HERE / 'config.yaml').read_text())['parameters']
RNG = np.random.default_rng(CFG['seed'])
SIDE = CFG['marker_side_m']
CAM = S.PinholeCamera.centered(640, 480, CFG['f_px'])
MODEL = MarkerModel(SIDE)
PCAM = camera_for_pnp(CameraIntrinsics(640, 480, CAM.K, np.zeros(5)), 'synthetic_camera', 'synthetic', False)
DET = ArucoMarkerDetector()
CHECKS = PoseCheckConfig(max_image_age_s=float('inf'))
PRIMARY = CFG['primary_method']
NOISE = CFG['image_noise_sigma']
(HERE / 'plots').mkdir(exist_ok=True)
(HERE / 'examples').mkdir(exist_ok=True)


def write_csv(name, rows):
    with open(HERE / name, 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(dict.fromkeys(k for r in rows for k in r)), restval='')
        w.writeheader()
        w.writerows(rows)


def rot_err_deg(R, T):
    return float(np.degrees(angle_between(R, T[:3, :3])))


def pose_from_view(z, view_deg, rng, lateral=0.25):
    """Marker at distance z, marker normal at `view_deg` from the optical axis in a random direction."""
    a = rng.uniform(0, 2 * np.pi)
    v = np.radians(view_deg)
    x = rng.uniform(-lateral, lateral) * z * 320 / CAM.fx
    y = rng.uniform(-lateral, lateral) * z * 240 / CAM.fy
    return S.facing_pose(x, y, z, v * np.cos(a), v * np.sin(a), rng.uniform(0, 2 * np.pi))


def render(T, seed, occluder=None):
    img, gt = S.render(CAM, [S.SyntheticMarker(0, SIDE, T)], texture_seed=seed)
    if occluder is not None:
        img = S.occlude_plane_region(img, CAM.K, T, occluder[0], value=occluder[1])
    return S.add_noise(img, NOISE, RNG), gt


def process(img, stamp=0.0, est=None, monitor=None):
    f = DET.detect(img, stamp=stamp, frame_id='synthetic_camera')
    st = (monitor or TargetMonitor(LABEL, 0)).update(f)
    res = (est or MarkerPoseEstimator(MODEL, PRIMARY, CHECKS)).estimate(st, f.image_size, f.frame_id, PCAM, None)
    return f, st, res


# ---------------------------------------------------------------- E1/E2 accuracy vs distance and viewing angle
def accuracy():
    rows = []
    cases = ([('distance', z, z, CFG['accuracy']['view_deg_for_distance']) for z in CFG['accuracy']['distances_m']]
             + [('viewing_angle', v, CFG['accuracy']['distance_for_angle_m'], v) for v in CFG['accuracy']['view_deg']])
    for sweep, level, z, view in cases:
        for k in range(CFG['trials']):
            T = pose_from_view(z, view, RNG)
            img, gt = render(T, int(RNG.integers(1_000_000)))
            f, st, res = process(img)
            if st.detection is None:
                rows.append(dict(sweep=sweep, level=level, trial=k, method='ippe_square', detected=0))
                continue
            c = st.detection.keypoints
            sols = {m: pnp.solve(m, c, PCAM.K, PCAM.D, MODEL) for m in ('ippe_square', 'ippe_square_lm', 'iterative')}
            for m, s in sols.items():
                best = s[0]
                r = dict(sweep=sweep, level=level, trial=k, method=m, detected=1, side_px=gt[0].side_px,
                         t_err_mm=1e3 * float(np.linalg.norm(best.t - T[:3, 3])),
                         depth_err_mm=1e3 * float(best.t[2] - T[2, 3]),
                         rot_err_deg=rot_err_deg(best.R, T), rms_px=best.rms_px)
                if m in ('ippe_square', 'ippe_square_lm'):
                    r['oracle_rot_err_deg'] = rot_err_deg(min(s, key=lambda q: rot_err_deg(q.R, T)).R, T)
                if m == PRIMARY:
                    r.update(cand_angle_deg=res.ambiguity.angle_deg if res.ambiguity else None,
                             ratio=res.ambiguity.ratio if res.ambiguity else None,
                             ambiguous=int(res.ambiguity.ambiguous) if res.ambiguity else 0,
                             valid=int(res.valid), reasons=' '.join(res.reasons), warnings=' '.join(res.warnings),
                             edge_support=res.edge_support)
                    if k == 0:
                        cv2.imwrite(str(HERE / 'examples' / f'{sweep}_{level}.jpg'),
                                    draw_pose(img, f, st, res, MODEL, PCAM.K, PCAM.D), [cv2.IMWRITE_JPEG_QUALITY, 90])
                rows.append(r)
    write_csv('accuracy.csv', rows)
    return rows


# ---------------------------------------------------------------- E3 ambiguity map (corner noise only)
def ambiguity_map():
    rows = []
    a = CFG['ambiguity']
    for method in ('ippe_square', 'ippe_square_lm'):
      for z in a['distances_m']:
        for view in a['view_deg']:
            flips = amb = acc_wrong = invalid = 0
            for k in range(a['trials']):
                T = pose_from_view(z, view, RNG, lateral=0.0)
                rvec, _ = cv2.Rodrigues(T[:3, :3])
                uv, _ = cv2.projectPoints(MODEL.object_points, rvec, T[:3, 3], CAM.K, np.zeros(5))
                c = uv.reshape(4, 2) + RNG.normal(0, a['corner_noise_px'], (4, 2))
                s = pnp.solve(method, c, CAM.K, np.zeros(5), MODEL)
                flips += rot_err_deg(s[0].R, T) > rot_err_deg(s[1].R, T) + 1.0 if len(s) > 1 else 0
                from helpers_synthetic import state_from_corners  # noqa: E402
                res = MarkerPoseEstimator(MODEL, method, CHECKS).estimate(
                    state_from_corners(c), (640, 480), 'synthetic_camera', PCAM, None)
                amb += bool(res.ambiguity and res.ambiguity.ambiguous)
                if res.valid:
                    acc_wrong += rot_err_deg(res.T_cam_marker[:3, :3], T) > a['wrong_deg']
                else:
                    invalid += 1
            n = a['trials']
            rows.append(dict(method=method, distance_m=z, view_deg=view, side_px=CAM.fx * SIDE / z, flip_rate=flips / n,
                             ambiguous_rate=amb / n, invalid_rate=invalid / n, accepted_wrong_rate=acc_wrong / n))
    write_csv('ambiguity_map.csv', rows)
    return rows


# ---------------------------------------------------------------- E4 occlusion: which check catches bad poses
def occlusion():
    rows = []
    o = CFG['occlusion']
    for frac in o['fractions']:
        for k in range(CFG['trials']):
            T = pose_from_view(o['distance_m'], o['view_deg'], RNG)
            occ = (S.corner_occluder(SIDE, frac, int(RNG.integers(4))), int(RNG.uniform(*o['occluder_grey']))) if frac else None
            img, gt = render(T, int(RNG.integers(1_000_000)), occ)
            f, st, res = process(img)
            if st.detection is None or res.candidate is None:
                rows.append(dict(fraction=frac, trial=k, detected=0))
                continue
            sol = res.candidate
            t_err = 1e3 * float(np.linalg.norm(sol.t - T[:3, 3]))
            r_err = rot_err_deg(sol.R, T)
            rows.append(dict(fraction=frac, trial=k, detected=1, t_err_mm=t_err, rot_err_deg=r_err,
                             bad=int(t_err > o['bad_t_mm'] or r_err > o['bad_rot_deg']),
                             rms_px=sol.rms_px, max_px=float(np.max(sol.reproj_px)), edge_support=res.edge_support,
                             rej_reprojection=int(any(x.startswith('reprojection') for x in res.reasons)),
                             rej_edge=int('edge_support_low' in res.reasons), valid=int(res.valid),
                             reasons=' '.join(res.reasons)))
            if k == 0 and frac in (0.1, 0.2):
                cv2.imwrite(str(HERE / 'examples' / f'occlusion_{frac}.jpg'),
                            draw_pose(img, f, st, res, MODEL, PCAM.K, PCAM.D), [cv2.IMWRITE_JPEG_QUALITY, 90])
    write_csv('occlusion.csv', rows)
    return rows


# ---------------------------------------------------------------- E5 sequence: loss, recovery, occlusion, outlier
def trajectory(k, n):
    s = k / n
    return make_transform(S.facing_pose(0, 0, 0.3)[:3, :3] @ rotvec_to_matrix([0.35 * np.sin(2 * np.pi * s), 0.2, 0.3 * s]),
                          [0.05 * np.sin(2 * np.pi * s), 0.02 * np.cos(2 * np.pi * s), 0.30 + 0.05 * s])


def sequence():
    q = CFG['sequence']
    n, fps = q['frames'], q['fps']
    est = MarkerPoseEstimator(MODEL, PRIMARY, CHECKS)
    mon = TargetMonitor(LABEL, 0)
    rows, vw = [], None
    dp = DesiredPose(S.facing_pose(0, 0, 0.25), SIDE, 'DICT_4X4_50', 0, 'manual')
    for k in range(n):
        T = trajectory(k, n)
        event = 'normal'
        if q['hidden'][0] <= k < q['hidden'][1]:
            event = 'hidden'
            img = S.add_noise(np.full((480, 640), 170, np.uint8), NOISE, RNG)
        else:
            occ = None
            if q['occluded'][0] <= k < q['occluded'][1]:
                event, occ = 'corner_occluded', (S.corner_occluder(SIDE, 0.2, 2), 120)
            img, _ = render(T, 5, occ)
            if k in q['outlier_frames']:
                event = 'outlier_corner'
        f = DET.detect(img, stamp=k / fps, frame_id='synthetic_camera')
        if k in q['outlier_frames'] and f.detections:        # simulate a wrong corner (e.g. mis-refinement)
            d = f.detections[0]
            kp = d.keypoints.copy()
            kp[1] += [q['outlier_px'], -q['outlier_px'] / 2]
            from ur3e_perception.core.detection import Detection
            f.detections = [Detection(d.method, d.label, d.instance_id, d.score, d.bbox, d.center, kp,
                                      d.keypoint_names, kp.copy(), None, d.area_px)]
        st = mon.update(f)
        res = est.estimate(st, f.image_size, f.frame_id, PCAM, None)
        out = res.T_cam_marker
        rows.append(dict(frame=k, t_s=k / fps, event=event, valid=int(res.valid), reasons=' '.join(res.reasons),
                         warnings=' '.join(res.warnings), recovered=int(res.recovered),
                         t_err_mm='' if out is None else 1e3 * float(np.linalg.norm(out[:3, 3] - T[:3, 3])),
                         rot_err_deg='' if out is None else rot_err_deg(out[:3, :3], T)))
        vis = draw_pose(img, f, st, res, MODEL, PCAM.K, PCAM.D, dp, {'rate_hz': fps, 'processing_ms': 0, 'age_ms': 0})
        if vw is None:
            vw = cv2.VideoWriter(str(HERE / 'examples' / 'sequence.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 30, (640, 480))
        vw.write(vis)
        if k in q['snapshot_frames']:
            cv2.imwrite(str(HERE / 'examples' / f'sequence_{k:03d}_{event}.jpg'), vis, [cv2.IMWRITE_JPEG_QUALITY, 90])
    vw.release()
    write_csv('sequence.csv', rows)
    return rows


# ---------------------------------------------------------------- E6 temporal filters
def filters():
    fz = CFG['filters']
    fps, n = fz['fps'], fz['frames']
    v_lin, w_ang = fz['ramp_speed_mps'], np.radians(fz['ramp_speed_dps'])
    seg = n // 3
    truth, meas = [], []
    for k in range(n):
        tau = min(max(k - seg, 0), seg) / fps          # static, ramp, static
        T = make_transform(S.facing_pose(0, 0, 0.3)[:3, :3] @ rotvec_to_matrix([0, w_ang * tau, 0]),
                           [v_lin * tau, 0, 0.3])
        rvec, _ = cv2.Rodrigues(T[:3, :3])
        uv, _ = cv2.projectPoints(MODEL.object_points, rvec, T[:3, 3], CAM.K, np.zeros(5))
        c = uv.reshape(4, 2) + RNG.normal(0, fz['corner_noise_px'], (4, 2))
        s = pnp.solve(PRIMARY, c, CAM.K, np.zeros(5), MODEL)
        best = min(s, key=lambda q: rot_err_deg(q.R, T))   # isolate filter behaviour from the flip ambiguity
        truth.append(T)
        meas.append(best.T_cam_marker)
    rows = []
    for name, kw in fz['candidates']:
        f = make_filter(name, **kw)
        t0 = time.perf_counter()
        out = [f.update(Tm, k / fps) for k, Tm in enumerate(meas)]
        us = 1e6 * (time.perf_counter() - t0) / n
        te = np.array([1e3 * (o[:3, 3] - t[:3, 3]) for o, t in zip(out, truth)])
        re = np.array([rot_err_deg(o[:3, :3], t) for o, t in zip(out, truth)])
        st = slice(seg - 60, seg)                    # last second of the first static part
        rp = slice(seg + 30, 2 * seg)                # ramp after 0.5 s
        lag_ms = float(np.mean(-te[rp, 0]) / (1e3 * v_lin) * 1e3)  # translation lag along x [ms]
        after = te[2 * seg: 2 * seg + 120, 0]
        settle = next((i for i in range(len(after)) if np.all(np.abs(after[i:]) < 3 * np.std(te[st, 0]) + 0.05)), len(after))
        rows.append(dict(filter=name, params=json.dumps(kw), static_std_x_mm=float(np.std(te[st, 0])),
                         static_std_rot_deg=float(np.std(re[st])), ramp_lag_ms=lag_ms,
                         ramp_mean_rot_err_deg=float(np.mean(re[rp])), settle_frames=int(settle), cost_us=us))
        if name in ('none', 'ema', 'one_euro', 'window') and kw.get('alpha', 0.3) == 0.3 and kw.get('n', 5) == 5:
            np.save(HERE / f'_trace_{name}.npy', te[:, 0])
    np.save(HERE / '_trace_truth.npy', np.array([1e3 * t[0, 3] for t in truth]))
    write_csv('filters.csv', rows)
    return rows


# ---------------------------------------------------------------- E7 timing
def timing():
    T = pose_from_view(0.35, 25, RNG)
    img, _ = render(T, 3)
    bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    st = TargetMonitor(LABEL, 0).update(DET.detect(bgr))
    c = st.detection.keypoints
    rows = []
    for name, fn in [('detect_with_edge_support', lambda: DET.detect(bgr)),
                     ('pnp_ippe_square', lambda: pnp.solve('ippe_square', c, PCAM.K, PCAM.D, MODEL)),
                     ('pnp_ippe_square_lm', lambda: pnp.solve('ippe_square_lm', c, PCAM.K, PCAM.D, MODEL)),
                     ('pnp_iterative', lambda: pnp.solve('iterative', c, PCAM.K, PCAM.D, MODEL)),
                     ('estimate_primary_with_checks', lambda: MarkerPoseEstimator(MODEL, PRIMARY, CHECKS).estimate(
                         st, (640, 480), 'synthetic_camera', PCAM, None))]:
        for _ in range(20):
            fn()
        ts = []
        for _ in range(300):
            t0 = time.perf_counter()
            fn()
            ts.append(time.perf_counter() - t0)
        rows.append(dict(step=name, median_us=1e6 * float(np.median(ts)), p95_us=1e6 * float(np.percentile(ts, 95))))
    write_csv('timing.csv', rows)
    return rows


if __name__ == '__main__':
    sys.path.insert(0, str(HERE))
    t0 = time.time()
    res = {'accuracy': accuracy(), 'ambiguity': ambiguity_map(), 'occlusion': occlusion(), 'sequence': sequence(),
           'filters': filters(), 'timing': timing()}
    print(f'done in {time.time() - t0:.0f} s')
