"""Synthetic closed-loop PBVS study (no ROS, no robot): imported controller + our measurement chain.

  python3 -m ur3e_pbvs.scripts.pbvs_sim --out experiments/pbvs/2026-11-30_pbvs_synthetic

Simulated measurement dynamics (one clock = simulated time):
  plant        1 kHz; the robot follows the commanded joint velocities exactly (ideal velocity tracking,
               zero-order hold between 100 Hz commands); FK = calibrated UR3e chain + hand-eye.
  camera       60 Hz captures; marker visible if its 4 corners are inside the 640x480 image, side >= 20 px,
               tilt < 75 deg; pose = truth + noise (per-axis translation std, isotropic rotation std);
               result (pose + status, or invalid status) delivered `latency` after capture, stamped with the
               capture time; losses: 'cover' (invalid status published), 'silent' (nothing published).
  joint states 500 Hz, stamped, delivered 1 ms later; 'joint_dropout' windows (nothing delivered).
  controller   100 Hz, MeasurementBuffer (as in the node) + compute_step(q_meas, target, now, joint_stamp).
The controller and the plant share the same kinematics unless `handeye_error` perturbs the TRUE hand-eye.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

import ur3e_control.core.ur3e_kinematics as K
from ur3e_geometry.transforms import angle_between, rotvec_to_matrix
from ur3e_pbvs.core.adapter import MeasurementBuffer, target_from_pose
from ur3e_pbvs.core.object_servo_controller import R_DESIRED_CAM_MARKER, UR3eObjectVisualServoController

KMAT = np.array([[603.84, 0.0, 333.57], [0.0, 603.90, 248.46], [0.0, 0.0, 1.0]])   # D435 factory 640x480
W, H = 640, 480
Q_REF_DEG = [-90.0, -112.0, -68.0, -90.0, 90.0, 0.0]                                 # camera looking down


def rot(axis, deg):
    a = np.asarray(axis, float)
    return rotvec_to_matrix(a / np.linalg.norm(a) * math.radians(deg))


@dataclass
class Scenario:
    name: str
    t0_mm: Tuple[float, float, float]                 # initial marker position in the camera frame
    R0: List[List[float]] = field(default_factory=lambda: R_DESIRED_CAM_MARKER.tolist())   # initial T_cam_marker rot
    duration_s: float = 10.0
    latency_s: float = 0.032                          # measured image age at estimate (~30 ms) + transport
    noise_t_mm: Tuple[float, float, float] = (0.02, 0.02, 0.10)   # x1 = measured static jitter (D435, 30 cm)
    noise_rot_deg: float = 0.4                        # x1 = face-on rotation jitter (worst case measured)
    noise_scale: float = 1.0
    losses: List[Tuple[float, float, str]] = field(default_factory=list)   # (t0, t1, 'cover' | 'silent')
    joint_dropouts: List[Tuple[float, float]] = field(default_factory=list)
    handeye_error: Optional[Tuple[float, float]] = None   # (deg about a fixed axis, mm) on the TRUE hand-eye
    seed: int = 0


def marker_corners(T_cam_marker, side=0.035):
    h = side / 2
    P = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    Pc = P @ T_cam_marker[:3, :3].T + T_cam_marker[:3, 3]
    if np.any(Pc[:, 2] <= 0.02):
        return None
    uv = Pc[:, :2] / Pc[:, 2:3] * [KMAT[0, 0], KMAT[1, 1]] + [KMAT[0, 2], KMAT[1, 2]]
    return uv


def visibility(T_cam_marker):
    """(visible, margin_px): margin = min distance of a corner to the image border (negative = outside)."""
    uv = marker_corners(T_cam_marker)
    if uv is None:
        return False, -1e3
    margin = float(min(uv[:, 0].min(), uv[:, 1].min(), W - 1 - uv[:, 0].max(), H - 1 - uv[:, 1].max()))
    side = min(np.linalg.norm(uv[k] - uv[(k + 1) % 4]) for k in range(4))
    tilt = math.degrees(math.acos(min(1.0, abs(T_cam_marker[2, 2]))))
    return (margin >= 0 and side >= 20 and tilt < 75), margin


def errors(T):
    """True pose errors w.r.t. t* = (0, 0, z*) handled by caller; here rotation parts."""
    R = T[:3, :3]
    tilt = math.degrees(math.acos(float(np.clip(-R[2, 2], -1, 1))))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return math.degrees(angle_between(R, R_DESIRED_CAM_MARKER)), tilt, yaw


def make_controller(params: dict, coupling: bool) -> UR3eObjectVisualServoController:
    keys = ('gain', 'control_depth', 'control_yaw', 'max_joint_speed_deg_s', 'max_joint_accel_deg_s2', 'damping_dls',
            'deadband_xy_m', 'deadband_z_m', 'deadband_yaw_deg', 'deadband_tilt_deg', 'max_target_age_s',
            'max_joint_age_s', 'clock_tolerance_s', 'realign_factor')
    kw = {k: params[k] for k in keys}
    return UR3eObjectVisualServoController(mode='PBVS', desired_z_m=params['desired_z_m'], pbvs_coupling=coupling, **kw)


def simulate(sc: Scenario, params: dict, coupling: bool):
    rng = np.random.default_rng(sc.seed)
    q = np.radians(Q_REF_DEG)
    # true hand-eye (possibly perturbed) vs the one the controller uses (module globals)
    R_tc_true, t_tc_true = K.R_TOOL0_CAM_CALIB.copy(), K.T_TOOL0_CAM_CALIB.copy()
    if sc.handeye_error:
        R_tc_true = rot([1, -1, 0.5], sc.handeye_error[0]) @ R_tc_true
        t_tc_true = t_tc_true + np.array([1, 1, 0]) / math.sqrt(2) * sc.handeye_error[1] / 1e3

    def cam_pose(qv):
        p, R, _, _ = K.compute_ur3e_fk_base_link(list(qv))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R @ R_tc_true, p + R @ t_tc_true
        return T

    T_cam0 = cam_pose(q)
    T_cm0 = np.eye(4)
    T_cm0[:3, :3], T_cm0[:3, 3] = np.asarray(sc.R0), np.asarray(sc.t0_mm) / 1e3
    T_base_marker = T_cam0 @ T_cm0

    ctrl = make_controller(params, coupling)
    buf = MeasurementBuffer()
    dt_plant, n = 0.001, int(round(sc.duration_s / 0.001))
    cam_period, ctl_period, js_period = 1 / 60, 0.01, 0.002
    pending: List[Tuple[float, float, Optional[np.ndarray], bool, str]] = []   # (deliver_t, stamp, T, valid, reason)
    js_pending: List[Tuple[float, float, np.ndarray]] = []
    js_latest: Optional[Tuple[float, np.ndarray]] = None
    next_cam, next_ctl, next_js = 0.0, 0.0, 0.0
    dq = np.zeros(6)
    rows, frames = [], []
    t_aligned = None
    nt = np.asarray(sc.noise_t_mm) / 1e3 * sc.noise_scale
    nr = math.radians(sc.noise_rot_deg) * sc.noise_scale

    def in_window(t, windows):
        return any(a <= t < b for a, b, *_ in windows)

    for k in range(n + 1):
        t = k * dt_plant
        T_cm = np.linalg.inv(cam_pose(q)) @ T_base_marker
        # camera capture
        if t >= next_cam - 1e-9:
            next_cam += cam_period
            loss = [m for a, b, m in sc.losses if a <= t < b]
            vis, margin = visibility(T_cm)
            frames.append((t, vis, margin))
            if loss and loss[0] == 'silent':
                pass                                                    # nothing published
            elif loss or not vis:
                pending.append((t + sc.latency_s, t, None, False, 'covered' if loss else 'out_of_view'))
            else:
                Tn = T_cm.copy()
                Tn[:3, 3] += rng.normal(0, 1, 3) * nt
                Tn[:3, :3] = rotvec_to_matrix(rng.normal(0, 1, 3) * nr / math.sqrt(3)) @ Tn[:3, :3]
                pending.append((t + sc.latency_s, t, Tn, True, ''))
        # joint states
        if t >= next_js - 1e-9:
            next_js += js_period
            if not in_window(t, [(a, b) for a, b in sc.joint_dropouts]):
                js_pending.append((t + 0.001, t, q.copy()))
        # deliveries
        while pending and pending[0][0] <= t + 1e-9:
            _, stamp, Tm, valid, reason = pending.pop(0)
            if valid:
                buf.on_pose(Tm, stamp)
            buf.on_status(valid, stamp, reason)
        while js_pending and js_pending[0][0] <= t + 1e-9:
            _, s, qm = js_pending.pop(0)
            js_latest = (s, qm)
        # controller
        if t >= next_ctl - 1e-9:
            next_ctl += ctl_period
            Tm, stamp = buf.latest()
            tgt = target_from_pose(Tm, stamp, KMAT) if Tm is not None else None
            if js_latest is None:
                res = ctrl.compute_step(list(q), None, now=t, joint_stamp=-1.0)
            else:
                res = ctrl.compute_step(list(js_latest[1]), tgt, now=t, joint_stamp=js_latest[0])
            dq = np.asarray(res.joint_velocities_rad_s)
            if res.status == 'ALIGNED' and t_aligned is None:
                t_aligned = t
            e_rot, tilt, yaw = errors(T_cm)
            Tb = cam_pose(q)
            rows.append(dict(t=t, status=res.status, stop_reason=res.stop_reason,
                             ex_mm=1e3 * T_cm[0, 3], ey_mm=1e3 * T_cm[1, 3], ez_mm=1e3 * (T_cm[2, 3] - params['desired_z_m']),
                             rot_err_deg=e_rot, tilt_deg=tilt, yaw_deg=yaw,
                             meas_age_ms=1e3 * (t - stamp) if stamp is not None else np.nan,
                             **{f'v{a}_mm_s': 1e3 * res.camera_twist[i] for i, a in enumerate('xyz')},
                             **{f'w{a}_deg_s': math.degrees(res.camera_twist[3 + i]) for i, a in enumerate('xyz')},
                             **{f'dq{i + 1}_deg_s': math.degrees(dq[i]) for i in range(6)},
                             cam_x=Tb[0, 3], cam_y=Tb[1, 3], cam_z=Tb[2, 3],
                             u_c=KMAT[0, 0] * T_cm[0, 3] / T_cm[2, 3] + KMAT[0, 2],
                             v_c=KMAT[1, 1] * T_cm[1, 3] / T_cm[2, 3] + KMAT[1, 2]))
        q = q + dq * dt_plant
    return rows, frames, t_aligned


def metrics(rows, frames, t_aligned, sc: Scenario):
    import pandas as pd
    d = pd.DataFrame(rows)
    last = d.iloc[-1]
    et = np.sqrt(d.ex_mm ** 2 + d.ey_mm ** 2 + d.ez_mm ** 2)
    dqs = d[[f'dq{i}_deg_s' for i in range(1, 7)]].values
    acc = np.diff(dqs, axis=0) / 0.01
    jerk = np.diff(acc, axis=0) / 0.01
    P = d[['cam_x', 'cam_y', 'cam_z']].values
    path = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    chord = float(np.linalg.norm(P[-1] - P[0]))
    fr = np.array([f[1] for f in frames])
    mg = np.array([f[2] for f in frames])
    # settle time: last time the TRUE error was outside 3 mm / 1.5 deg (the ALIGNED box is 2 mm lateral and
    # 2 mm depth, i.e. up to 2.8 mm, and 1 deg tilt / 1 deg yaw)
    out = (et > 3.0) | (d.rot_err_deg > 1.5)
    settle = float(d.t[out].max() + 0.01) if out.any() else 0.0
    m = dict(aligned_first_s=None if t_aligned is None else round(t_aligned, 3),
             settle_3mm_1p5deg_s=round(settle, 3) if settle < d.t.max() else None,
             final_t_err_mm=round(float(et.iloc[-1]), 3),
             final_t_err_xyz_mm=[round(float(last[c]), 3) for c in ('ex_mm', 'ey_mm', 'ez_mm')],
             final_rot_err_deg=round(float(last.rot_err_deg), 3), final_tilt_deg=round(float(last.tilt_deg), 3),
             final_yaw_deg=round(float(last.yaw_deg), 3),
             max_lateral_err_mm=round(float(np.sqrt(d.ex_mm ** 2 + d.ey_mm ** 2).max()), 2),
             min_corner_margin_px=round(float(mg.min()), 1), visible_frames_pct=round(100 * float(fr.mean()), 2),
             camera_path_mm=round(1e3 * path, 1), straightness=round(path / chord, 3) if chord > 1e-4 else None,
             peak_joint_speed_deg_s=round(float(np.abs(dqs).max()), 2),
             peak_joint_accel_deg_s2=round(float(np.abs(acc).max()), 2),
             rms_joint_jerk_deg_s3=round(float(np.sqrt((jerk ** 2).mean())), 1),
             status_final=str(last.status))
    for a, b, kind in sc.losses:
        w = d[(d.t >= a) & (d.t < b)]
        speed = np.abs(w[[f'dq{i}_deg_s' for i in range(1, 7)]].values).max(axis=1)
        stopped = w.t[speed < 1e-6]
        m[f'loss_{kind}_{a:g}s'] = dict(t_to_zero_s=round(float(stopped.min() - a), 3) if len(stopped) else None,
                                        speed_at_start_deg_s=round(float(speed[0]), 2) if len(speed) else None,
                                        statuses=sorted(set(w.status)), reasons=sorted(set(w.stop_reason) - {''}))
    for a, b in sc.joint_dropouts:
        w = d[(d.t >= a) & (d.t < b)]
        m[f'joint_dropout_{a:g}s'] = dict(statuses=sorted(set(w.status)), reasons=sorted(set(w.stop_reason) - {''}))
    return d, m


def scenarios() -> List[Scenario]:
    Rd = R_DESIRED_CAM_MARKER
    comb = (rot([0, 0, 1], 25) @ rot([1, 1, 0], 12) @ Rd).tolist()
    S = [
        Scenario('translation', (40, -30, 280)),
        Scenario('tilt_x_centred', (0, 0, 200), (rot([1, 0, 0], 12) @ Rd).tolist()),
        Scenario('tilt_y_centred', (0, 0, 200), (rot([0, 1, 0], -12) @ Rd).tolist()),
        Scenario('yaw_centred', (0, 0, 200), (rot([0, 0, 1], 30) @ Rd).tolist()),
        Scenario('combined', (50, -40, 300), comb),
        Scenario('combined_large', (70, 50, 320), (rot([0, 0, 1], 60) @ rot([1, 0, 0], 20) @ Rd).tolist(), duration_s=15.0),
        Scenario('loss_cover', (50, -40, 300), comb, losses=[(1.0, 1.6, 'cover')]),
        Scenario('loss_silent_stale', (50, -40, 300), comb, losses=[(1.0, 1.4, 'silent')]),
        Scenario('joint_dropout', (50, -40, 300), comb, joint_dropouts=[(1.0, 1.2)]),
        Scenario('handeye_error_5deg_5mm', (50, -40, 300), comb, handeye_error=(5.0, 5.0)),
    ]
    for lat in (0.0, 0.032, 0.066, 0.083):
        for ns in (0.0, 1.0, 3.0):
            S.append(Scenario(f'robust_lat{int(lat * 1e3)}ms_noise{ns:g}x', (50, -40, 300), comb, latency_s=lat,
                              noise_scale=ns, seed=7))
    return S


def plot_pair(name, runs, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 2, figsize=(13, 10))
    sty = {'original': '-', 'coupled': '--'}
    for law, (d, m, sc) in runs.items():
        ls = sty[law]
        for c, col in (('ex_mm', 'C0'), ('ey_mm', 'C1'), ('ez_mm', 'C2')):
            ax[0, 0].plot(d.t, d[c], ls, color=col, label=f'{c[:2]} {law}')
        for c, col in (('tilt_deg', 'C3'), ('yaw_deg', 'C4'), ('rot_err_deg', 'k')):
            ax[0, 1].plot(d.t, d[c], ls, color=col, label=f'{c.split("_")[0]} {law}')
        for i, a in enumerate('xyz'):
            ax[1, 0].plot(d.t, d[f'v{a}_mm_s'], ls, color=f'C{i}', label=f'v{a} {law}')
            ax[1, 1].plot(d.t, d[f'w{a}_deg_s'], ls, color=f'C{i}', label=f'ω{a} {law}')
        for i in range(1, 7):
            ax[2, 0].plot(d.t, d[f'dq{i}_deg_s'], ls, color=f'C{i - 1}', lw=1, label=f'q{i} {law}' if law == 'original' else None)
        ax[2, 1].plot(d.u_c, d.v_c, ls, label=f'marker centre, {law}')
        ax[2, 1].plot(d.u_c.iloc[0], d.v_c.iloc[0], 'ko', ms=4)
    for a, b, kind in runs['original'][2].losses:
        for x in ax.flat[:5]:
            x.axvspan(a, b, color='0.85', zorder=0)
    for a, b in runs['original'][2].joint_dropouts:
        for x in ax.flat[:5]:
            x.axvspan(a, b, color='mistyrose', zorder=0)
    ax[0, 0].set(title='Translation error (true) [mm]', xlabel='t [s]')
    ax[0, 1].set(title='Orientation error (true) [deg]', xlabel='t [s]')
    ax[1, 0].set(title='Camera linear velocity [mm/s]', xlabel='t [s]')
    ax[1, 1].set(title='Camera angular velocity [deg/s]', xlabel='t [s]')
    ax[2, 0].set(title='Joint velocities [deg/s]  (solid original, dashed coupled)', xlabel='t [s]')
    ax[2, 1].set(title='Marker centre in the image [px]', xlim=(0, W), ylim=(H, 0), xlabel='u', ylabel='v')
    ax[2, 1].add_patch(matplotlib.patches.Rectangle((0, 0), W, H, fill=False, ec='k'))
    ax[2, 1].plot(KMAT[0, 2], KMAT[1, 2], 'r+', ms=12, label='desired (principal point)')
    for x in ax.flat:
        x.grid(alpha=0.3)
        x.legend(fontsize=6, ncol=2)
    mo, mc = runs['original'][1], runs['coupled'][1]
    fig.suptitle(f'{name}: original vs coupled PBVS  |  settle (3 mm, 1.5°): {mo["settle_3mm_1p5deg_s"]} s vs '
                 f'{mc["settle_3mm_1p5deg_s"]} s  |  max lateral {mo["max_lateral_err_mm"]} vs {mc["max_lateral_err_mm"]} mm')
    fig.tight_layout()
    fig.savefig(out / f'{name}.png', dpi=110)
    plt.close(fig)


def plot_robustness(summary, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rob = [r for r in summary if r['scenario'].startswith('robust_')]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    for law, ls in (('original', '-o'), ('coupled', '--s')):
        for ns, col in ((0.0, 'C0'), (1.0, 'C1'), (3.0, 'C2')):
            R = sorted([r for r in rob if r['law'] == law and r['noise_scale'] == ns], key=lambda r: r['latency_ms'])
            lat = [r['latency_ms'] for r in R]
            ax[0].plot(lat, [r['settle_3mm_1p5deg_s'] or np.nan for r in R], ls, color=col, label=f'{law}, noise {ns:g}x')
            ax[1].plot(lat, [r['final_t_err_mm'] for r in R], ls, color=col, label=f'{law}, noise {ns:g}x')
            ax[2].plot(lat, [r['rms_joint_jerk_deg_s3'] for r in R], ls, color=col, label=f'{law}, noise {ns:g}x')
    ax[0].set(xlabel='perception latency [ms]', ylabel='settle time [s]', title='Settling (3 mm, 1.5°)')
    ax[1].set(xlabel='perception latency [ms]', ylabel='[mm]', title='Final translation error (true)')
    ax[2].set(xlabel='perception latency [ms]', ylabel='[deg/s³]', title='RMS joint jerk (smoothness)')
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(out / 'robustness_latency_noise.png', dpi=110)
    plt.close(fig)


def main(argv=None):
    import pandas as pd
    import yaml
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--params', default=str(Path(__file__).resolve().parents[2] / 'config' / 'pbvs.yaml'))
    ap.add_argument('--only', default='')
    a = ap.parse_args(argv)
    out = Path(a.out)
    (out / 'runs').mkdir(parents=True, exist_ok=True)
    (out / 'plots').mkdir(exist_ok=True)
    src = K.load_calibration(*K.preliminary_calibration_paths())
    params = yaml.safe_load(Path(a.params).read_text())['pbvs_dry_run']['ros__parameters']
    params['desired_z_m'] = 0.20
    summary, allm = [], {}
    for sc in scenarios():
        if a.only and a.only not in sc.name:
            continue
        runs = {}
        for law, coupling in (('original', False), ('coupled', True)):
            rows, frames, t_al = simulate(copy.deepcopy(sc), params, coupling)
            d, m = metrics(rows, frames, t_al, sc)
            d.to_csv(out / 'runs' / f'{sc.name}__{law}.csv', index=False, float_format='%.5g')
            runs[law] = (d, m, sc)
            allm[f'{sc.name}__{law}'] = m
            summary.append(dict(scenario=sc.name, law=law, latency_ms=round(1e3 * sc.latency_s),
                                noise_scale=sc.noise_scale, **{k: v for k, v in m.items() if not isinstance(v, (dict, list))}))
            print(f'{sc.name:32s} {law:8s} aligned {m["aligned_first_s"]} settle {m["settle_3mm_1p5deg_s"]} '
                  f'final {m["final_t_err_mm"]} mm {m["final_rot_err_deg"]} deg  lateral max {m["max_lateral_err_mm"]} '
                  f'margin {m["min_corner_margin_px"]} px  {m["status_final"]}', flush=True)
        if not sc.name.startswith('robust_') or sc.name == 'robust_lat83ms_noise3x':
            plot_pair(sc.name, runs, out / 'plots')
    pd.DataFrame(summary).to_csv(out / 'summary.csv', index=False)
    plot_robustness(summary, out / 'plots')
    cfg = dict(controller_params=params, calibration=src, calibration_status='PRELIMINARY (see PROVENANCE.md)',
               intrinsics='D435 factory 640x480', marker_side_m=0.035, q_start_deg=Q_REF_DEG,
               desired='t* = (0, 0, 0.20) m, R* = diag(1, -1, -1)',
               scenarios=[asdict(s) for s in scenarios() if not a.only or a.only in s.name])
    (out / 'config.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    (out / 'metrics.json').write_text(json.dumps(allm, indent=1))


if __name__ == '__main__':
    main()
