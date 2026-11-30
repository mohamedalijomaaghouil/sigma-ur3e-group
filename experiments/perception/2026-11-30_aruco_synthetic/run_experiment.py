"""Synthetic validation of the ArUco detector (SYNTHETIC DATA ONLY: no physical camera or marker).

Reproduce (from the repository root):
  python3 experiments/perception/2026-11-30_aruco_synthetic/run_experiment.py

Writes next to this file: results.csv (one row per trial), sequence.csv (loss/recovery),
latency.csv, metrics.json, plots/*.png, examples/*.png and examples/loss_recovery.mp4 (not in git).
Every random choice comes from config.yaml's seed, so the results are reproducible.
"""
from __future__ import annotations

import csv
import json
import platform
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / 'ros2_ws/src/ur3e_perception'))

from ur3e_perception.core import synthetic as S  # noqa: E402
from ur3e_perception.core.aruco import LABEL, ArucoConfig, ArucoMarkerDetector  # noqa: E402
from ur3e_perception.core.detection import TargetMonitor, TargetStatus, select_target  # noqa: E402
from ur3e_perception.core.visualization import draw_frame  # noqa: E402

CFG = yaml.safe_load((HERE / 'config.yaml').read_text())
P = CFG['parameters']
CAM = S.PinholeCamera.centered(P['camera']['width'], P['camera']['height'], P['camera']['f_px'])
SIDE = P['marker_side_m']
TARGET = P['target_id']
DICT = P['dictionary']
N = P['trials_per_level']
RNG = np.random.default_rng(P['seed'])
DETECTORS = {r: ArucoMarkerDetector(ArucoConfig(dictionary=DICT, target_id=TARGET, corner_refinement=r))
             for r in P['refinements']}
PRIMARY = 'subpix'

ROWS = []
FIELDS = ['sweep', 'level', 'trial', 'refinement', 'side_px', 'detected', 'status', 'n_markers',
          'false_ids', 'corner_rmse_px', 'corner_max_px', 'center_err_px', 'mean_du_px', 'mean_dv_px',
          'processing_ms']


def jitter_pose(z, tilt=0.0, inplane=None):
    """Random lateral position (marker fully in view), small tilt jitter, random in-plane angle."""
    x = RNG.uniform(-0.25, 0.25) * z * CAM.width / CAM.fx * 0.5
    y = RNG.uniform(-0.25, 0.25) * z * CAM.height / CAM.fy * 0.5
    a = RNG.uniform(0, 2 * np.pi)
    return S.facing_pose(x, y, z, tilt_x=tilt * np.cos(a) + RNG.normal(0, 0.03),
                         tilt_y=tilt * np.sin(a) + RNG.normal(0, 0.03),
                         inplane=RNG.uniform(0, 2 * np.pi) if inplane is None else inplane)


def evaluate(sweep, level, trial, img, gt_list, refinements=(PRIMARY,)):
    gt = {g.marker_id: g for g in gt_list if g.dictionary == DICT}
    for r in refinements:
        f = DETECTORS[r].detect(img)
        res = select_target(f, LABEL, TARGET)
        row = dict(sweep=sweep, level=level, trial=trial, refinement=r,
                   side_px=f'{gt[TARGET].side_px:.2f}' if TARGET in gt else '',
                   detected=int(res.status is TargetStatus.DETECTED), status=res.status.value,
                   n_markers=len(f.detections),
                   false_ids=sum(1 for d in f.detections if d.instance_id not in gt),
                   corner_rmse_px='', corner_max_px='', center_err_px='', mean_du_px='', mean_dv_px='',
                   processing_ms=f'{1e3 * f.processing_time_s:.3f}')
        if res.detection is not None and TARGET in gt:
            e = S.corner_errors(res.detection.keypoints, gt[TARGET].corners)
            bias = (res.detection.keypoints - gt[TARGET].corners).mean(axis=0)   # common shift of the 4 corners
            row.update(mean_du_px=f'{bias[0]:.4f}', mean_dv_px=f'{bias[1]:.4f}')
            row.update(corner_rmse_px=f'{np.sqrt(np.mean(e ** 2)):.4f}', corner_max_px=f'{e.max():.4f}',
                       center_err_px=f'{np.linalg.norm(res.detection.center - gt[TARGET].center):.4f}')
        ROWS.append(row)
    return f


def save_example(name, img, refinement=PRIMARY):
    f = DETECTORS[refinement].detect(img)
    s = TargetMonitor(LABEL, TARGET).update(f)
    cv2.imwrite(str(HERE / 'examples' / f'{name}.jpg'), draw_frame(img, f, s, TARGET), [cv2.IMWRITE_JPEG_QUALITY, 90])


def base(z=None, tilt=0.0, inplane=None):
    z = P['base_distance_m'] if z is None else z
    T = jitter_pose(z, tilt, inplane)
    img, gt = S.render(CAM, [S.SyntheticMarker(TARGET, SIDE, T, DICT)], texture_seed=int(RNG.integers(1_000_000)))
    return img, gt, T


def noise(img, sigma=None):
    return S.add_noise(img, P['sensor_noise_sigma'] if sigma is None else sigma, RNG)


def run_sweeps():
    sw = P['sweeps']
    for z in sw['distance_m']:                                          # distance (apparent size)
        for t in range(N):
            img, gt, _ = base(z=z, tilt=0.2)
            evaluate('distance', z, t, noise(img), gt, refinements=P['refinements'])
        save_example(f'distance_{z:.2f}m', noise(img))
    for deg in sw['viewing_angle_deg']:                                 # viewing angle
        for t in range(N):
            img, gt, _ = base(tilt=np.deg2rad(deg))
            evaluate('viewing_angle', deg, t, noise(img), gt, refinements=P['refinements'])
        save_example(f'viewing_angle_{deg}deg', noise(img))
    for deg in sw['inplane_deg']:                                       # in-plane rotation
        for t in range(N):
            img, gt, _ = base(tilt=0.2, inplane=np.deg2rad(deg))
            evaluate('inplane_rotation', deg, t, noise(img), gt)
    for g in sw['exposure_gain']:                                       # under/over exposure
        for t in range(N):
            img, gt, _ = base(tilt=0.2)
            evaluate('exposure_gain', g, t, noise(S.scale_intensity(img, g)), gt)
        save_example(f'exposure_gain_{g}', noise(S.scale_intensity(img, g)))
    for c in sw['contrast']:                                            # low contrast
        for t in range(N):
            img, gt, _ = base(tilt=0.2)
            evaluate('contrast', c, t, noise(S.contrast(img, c)), gt)
        save_example(f'contrast_{c}', noise(S.contrast(img, c)))
    for low in sw['shading_low_gain']:                                  # uneven illumination
        for t in range(N):
            img, gt, _ = base(tilt=0.2)
            evaluate('shading', low, t, noise(S.illumination_gradient(img, low)), gt)
        save_example(f'shading_{low}', noise(S.illumination_gradient(img, low)))
    for L in sw['motion_blur_px']:                                      # motion blur
        for t in range(N):
            img, gt, _ = base(tilt=0.2)
            evaluate('motion_blur', L, t, noise(S.motion_blur(img, L, RNG.uniform(0, np.pi))), gt,
                     refinements=P['refinements'])
        save_example(f'motion_blur_{L}px', noise(S.motion_blur(img, L, 0.3)))
    for s in sw['noise_sigma']:                                         # sensor noise
        for t in range(N):
            img, gt, _ = base(tilt=0.2)
            evaluate('noise', s, t, noise(img, s), gt, refinements=P['refinements'])
    for kind, maker in (('occlusion_corner', S.corner_occluder), ('occlusion_band', S.band_occluder)):
        for fr in sw['occlusion_fraction']:                             # partial occlusion
            for t in range(N):
                img, gt, T = base(tilt=0.2)
                region = maker(SIDE, fr) if kind == 'occlusion_band' else maker(SIDE, fr, int(RNG.integers(4)))
                occ = S.occlude_plane_region(img, CAM.K, T, region) if fr > 0 else img
                evaluate(kind, fr, t, noise(occ), gt)
            save_example(f'{kind}_{fr}', noise(occ))
    # multiple markers: target + 3 distractor IDs + a marker of another dictionary
    for t in range(N):
        z = P['base_distance_m']
        ms = [S.SyntheticMarker(i, SIDE, S.facing_pose(x, y, z + RNG.uniform(-0.05, 0.05),
                                                     RNG.normal(0, 0.2), RNG.normal(0, 0.2), RNG.uniform(0, 6.28)),
                                d)
              for i, x, y, d in [(TARGET, -0.07, -0.04, DICT), (1, 0.07, -0.04, DICT), (2, -0.07, 0.05, DICT),
                                 (3, 0.07, 0.05, DICT), (TARGET, 0.0, 0.0, 'DICT_6X6_250')]]
        img, gt = S.render(CAM, ms, texture_seed=int(RNG.integers(1_000_000)))
        evaluate('multiple_markers', 4, t, noise(img), gt)
    save_example('multiple_markers', noise(img))
    for t in range(N):                                                  # two copies of the target
        ms = [S.SyntheticMarker(TARGET, SIDE, S.facing_pose(x, 0.0, P['base_distance_m']), DICT) for x in (-0.06, 0.06)]
        img, gt = S.render(CAM, ms, texture_seed=int(RNG.integers(1_000_000)))
        evaluate('duplicate_target', 2, t, noise(img), gt[:1])
    save_example('duplicate_target', noise(img))


def run_sequence():
    """Loss and recovery: the marker slides out of the image, comes back, then is occluded."""
    n = P['sequence']['frames']
    det = DETECTORS[PRIMARY]
    mon = TargetMonitor(LABEL, TARGET, lost_after_frames=P['sequence']['lost_after_frames'])
    z = P['base_distance_m']
    x_out = 0.5 * z * CAM.width / CAM.fx + 0.06      # fully outside the field of view
    rows, writer = [], None
    for k in range(n):
        ph = k / n
        x = 0.0 if ph < 0.15 else (x_out * min(1.0, (ph - 0.15) / 0.15) if ph < 0.4 else
                                   x_out * max(0.0, 1 - (ph - 0.4) / 0.15))
        T = S.facing_pose(x, 0.0, z, 0.25, 0.1, 0.3 + 0.5 * ph)
        try:
            img, gt = S.render(CAM, [S.SyntheticMarker(TARGET, SIDE, T, DICT)], texture_seed=3)
            c = gt[0].corners
            inside = np.all((c[:, 0] >= 0) & (c[:, 0] <= CAM.width - 1) & (c[:, 1] >= 0) & (c[:, 1] <= CAM.height - 1))
        except ValueError:
            img, inside = np.full((CAM.height, CAM.width), 170, np.uint8), False
        occluded = 0.7 <= ph < 0.8
        if occluded:
            img = S.occlude_plane_region(img, CAM.K, T, S.band_occluder(SIDE, 0.5))
        img = noise(img)
        f = det.detect(img, stamp=k / P['sequence']['fps'], frame_id='synthetic_camera')
        s = mon.update(f)
        truth_visible = bool(inside and not occluded)
        rows.append(dict(frame=k, stamp_s=f'{f.stamp:.4f}', truth_visible=int(truth_visible),
                         status=s.status.value, has_detection=int(s.detection is not None), lost=int(s.lost),
                         recovered=int(s.recovered), consecutive_misses=s.consecutive_misses,
                         corner_rmse_px=(f'{np.sqrt(np.mean(S.corner_errors(s.detection.keypoints, gt[0].corners) ** 2)):.4f}'
                                         if s.detection is not None else '')))
        vis = draw_frame(img, f, s, TARGET)
        if writer is None:
            writer = cv2.VideoWriter(str(HERE / 'examples' / 'loss_recovery.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                                     P['sequence']['fps'], (vis.shape[1], vis.shape[0]))
        writer.write(vis)
        if k in (5, int(0.3 * n), int(0.75 * n), n - 3):
            cv2.imwrite(str(HERE / 'examples' / f'sequence_frame_{k:03d}.jpg'), vis, [cv2.IMWRITE_JPEG_QUALITY, 90])
    writer.release()
    with open(HERE / 'sequence.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return rows


def run_latency():
    rows = []
    for (w, h, f) in P['latency']['resolutions']:
        cam = S.PinholeCamera.centered(w, h, f)
        img, _ = S.render(cam, [S.SyntheticMarker(TARGET, SIDE, S.facing_pose(0.01, 0.0, 0.5, 0.3, 0.1, 0.4), DICT)],
                          texture_seed=5, supersample=2)
        img = S.add_noise(img, P['sensor_noise_sigma'], RNG)
        bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        empty = S.add_noise(np.full_like(img, 170), P['sensor_noise_sigma'], RNG)
        for r in P['refinements']:
            det = DETECTORS[r]
            for case, im in (('marker_bgr', bgr), ('no_marker_gray', empty)):
                for _ in range(10):
                    det.detect(im)  # warm-up
                ts = [det.detect(im).processing_time_s for _ in range(P['latency']['repeats'])]
                ms = 1e3 * np.asarray(ts)
                rows.append(dict(resolution=f'{w}x{h}', refinement=r, case=case, n=len(ms),
                                 median_ms=f'{np.median(ms):.3f}', p95_ms=f'{np.percentile(ms, 95):.3f}',
                                 max_ms=f'{ms.max():.3f}', fps_at_median=f'{1e3 / np.median(ms):.1f}'))
    with open(HERE / 'latency.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return rows


def summarize(seq_rows, lat_rows):
    import collections
    groups = collections.defaultdict(list)
    for r in ROWS:
        groups[(r['sweep'], r['level'], r['refinement'])].append(r)
    table = []
    for (sw, lvl, ref), rs in groups.items():
        e = np.array([float(r['corner_rmse_px']) for r in rs if r['corner_rmse_px']])
        c = np.array([float(r['center_err_px']) for r in rs if r['center_err_px']])
        sp = [float(r['side_px']) for r in rs if r['side_px']]
        table.append(dict(sweep=sw, level=lvl, refinement=ref, trials=len(rs),
                          detection_rate=float(np.mean([r['detected'] for r in rs])),
                          ambiguous=int(sum(r['status'] == 'ambiguous' for r in rs)),
                          false_ids=int(sum(r['false_ids'] for r in rs)),
                          side_px_mean=float(np.mean(sp)) if sp else None,
                          corner_rmse_px_median=float(np.median(e)) if e.size else None,
                          corner_rmse_px_p95=float(np.percentile(e, 95)) if e.size else None,
                          center_err_px_median=float(np.median(c)) if c.size else None,
                          mean_shift_px=[float(np.mean([float(r[k]) for r in rs if r[k]])) if e.size else None
                                         for k in ('mean_du_px', 'mean_dv_px')]))
    vis = [r for r in seq_rows if r['truth_visible']]
    hid = [r for r in seq_rows if not r['truth_visible']]
    seq = dict(frames=len(seq_rows), visible_frames=len(vis), hidden_frames=len(hid),
               detected_when_visible=int(sum(r['has_detection'] for r in vis)),
               output_when_hidden=int(sum(r['has_detection'] for r in hid)),
               recoveries=int(sum(r['recovered'] for r in seq_rows)))
    return table, seq


def plots(table, lat_rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    (HERE / 'plots').mkdir(exist_ok=True)
    def series(sw, ref, key):
        rs = sorted((r for r in table if r['sweep'] == sw and r['refinement'] == ref), key=lambda r: r['level'])
        return [r['level'] for r in rs], [r[key] if r[key] is not None else np.nan for r in rs], rs
    colours = {'subpix': '#1f77b4', 'none': '#7f7f7f', 'contour': '#2ca02c', 'apriltag': '#d62728'}
    # accuracy vs size / angle / blur / noise, for each refinement
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    for ax, (sw, xlabel) in zip(axes.ravel(), [('distance', 'marker side in the image [px]'),
                                              ('viewing_angle', 'viewing angle [deg]'),
                                              ('motion_blur', 'motion blur length [px]'),
                                              ('noise', 'noise σ [grey levels]')]):
        for ref in P['refinements']:
            x, y, rs = series(sw, ref, 'corner_rmse_px_median')
            if sw == 'distance':
                x = [r['side_px_mean'] for r in rs]
            ax.plot(x, y, 'o-', color=colours[ref], label=ref, ms=4)
        ax.set_xlabel(xlabel); ax.set_ylabel('corner RMSE, median [px]'); ax.grid(alpha=0.3)
        if sw == 'distance':
            ax.set_xscale('log')
    axes[0, 0].legend(title='refinement')
    fig.suptitle('ArUco corner accuracy — SYNTHETIC images (detected trials only)')
    fig.tight_layout(); fig.savefig(HERE / 'plots' / 'corner_accuracy.png', dpi=130); plt.close(fig)
    # detection rate per sweep (primary refinement)
    sweeps = ['distance', 'viewing_angle', 'exposure_gain', 'contrast', 'shading', 'motion_blur', 'noise',
              'occlusion_corner', 'occlusion_band']
    fig, axes = plt.subplots(3, 3, figsize=(11, 8.5))
    for ax, sw in zip(axes.ravel(), sweeps):
        x, y, rs = series(sw, PRIMARY, 'detection_rate')
        if sw == 'distance':
            x = [r['side_px_mean'] for r in rs]; ax.set_xscale('log'); ax.set_xlabel('side [px]')
        ax.plot(x, y, 'o-', color=colours[PRIMARY]); ax.set_ylim(-0.05, 1.05); ax.set_title(sw); ax.grid(alpha=0.3)
    fig.suptitle(f'Detection rate of ID {TARGET} ({PRIMARY}) — SYNTHETIC images, {N} trials per level')
    fig.tight_layout(); fig.savefig(HERE / 'plots' / 'detection_rate.png', dpi=130); plt.close(fig)
    # latency
    fig, ax = plt.subplots(figsize=(7, 4))
    res = list(dict.fromkeys(r['resolution'] for r in lat_rows))
    w = 0.8 / len(P['refinements'])
    for k, ref in enumerate(P['refinements']):
        v = [float(next(r['median_ms'] for r in lat_rows if r['resolution'] == rr and r['refinement'] == ref
                        and r['case'] == 'marker_bgr')) for rr in res]
        ax.bar(np.arange(len(res)) + k * w, v, w, label=ref, color=colours[ref])
    ax.set_xticks(np.arange(len(res)) + w * (len(P['refinements']) - 1) / 2); ax.set_xticklabels(res)
    ax.set_ylabel('processing time, median [ms]'); ax.legend(); ax.grid(axis='y', alpha=0.3)
    ax.set_title(f'Detector latency on {platform.machine()} (one marker, BGR input)')
    fig.tight_layout(); fig.savefig(HERE / 'plots' / 'latency.png', dpi=130); plt.close(fig)


def main():
    t0 = time.time()
    (HERE / 'examples').mkdir(exist_ok=True)
    run_sweeps()
    seq_rows = run_sequence()
    lat_rows = run_latency()
    with open(HERE / 'results.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, FIELDS)
        w.writeheader()
        w.writerows(ROWS)
    table, seq = summarize(seq_rows, lat_rows)
    plots(table, lat_rows)
    metrics = json.loads((HERE / 'metrics.json').read_text()) if (HERE / 'metrics.json').exists() else {}
    metrics.update({
        'schema_version': 1, 'subsystem': 'perception', 'experiment_id': HERE.name,
        'title': 'ArUco detector: synthetic accuracy, robustness, loss/recovery and latency',
        'date': CFG['date'], 'validation_level': 'offline', 'data_kind': 'synthetic',
        'environment': {'opencv': cv2.__version__, 'aruco_api': DETECTORS[PRIMARY].api,
                        'numpy': np.__version__, 'python': platform.python_version(),
                        'machine': platform.machine()},
        'sweeps': table, 'loss_recovery': seq, 'latency': lat_rows,
        'runtime_s': round(time.time() - t0, 1),
    })
    (HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))
    print(json.dumps({'loss_recovery': seq, 'runtime_s': metrics['runtime_s']}, indent=1))


if __name__ == '__main__':
    main()
