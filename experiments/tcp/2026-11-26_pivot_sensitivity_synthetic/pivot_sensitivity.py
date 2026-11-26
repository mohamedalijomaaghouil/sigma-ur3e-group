"""Monte Carlo sensitivity, rank and conditioning study of the pivot calibration (SYNTHETIC ONLY).

Written for the independent review of 2026-11-26 (approved as offline validation evidence), then
saved here so that it is reproducible. It only calls the package code (ur3e_calibration.core.pivot /
pivot_synthetic) and writes CSV files here and PNG plots in plots/. Seeded: reruns give the same numbers.
No robot, no hardware data. Every number it produces is synthetic.

    cd ros2_ws/src/ur3e_calibration
    PYTHONPATH=. python3 -B ../../../experiments/tcp/2026-11-26_pivot_sensitivity_synthetic/pivot_sensitivity.py

Tip error = || p_tool0_tip_estimated - p_tool0_tip_true || in mm.
Defaults (same as experiments/tcp/2026-11-26_pivot_synthetic): 12 poses, tilt <= 30 deg, spin
+-45 deg, sigma_t = 0.1 mm per axis, sigma_r = 0.02 deg per axis, sigma_pivot = 0.05 mm per axis,
tool point 181.5 mm from the flange, divot at (0.30, -0.20, 0.05) m. N_TRIALS seeds per setting.
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from ur3e_calibration.core.pivot import pivot_calibration  # noqa: E402
from ur3e_calibration.core.pivot_synthetic import synthetic_pivot_poses  # noqa: E402

OUT = Path(__file__).resolve().parent
PLOTS = OUT / 'plots'
N_TRIALS = 300
TIP = np.array([0.0005, -0.0008, 0.1815])
PIVOT = np.array([0.30, -0.20, 0.05])
BASE = dict(n_poses=12, max_tilt_deg=30.0, max_spin_deg=45.0, sigma_t=1e-4, sigma_r_deg=0.02, sigma_pivot=5e-5)


def run(setting: dict, n_trials: int = N_TRIALS) -> dict:
    kw = {**BASE, **setting}
    err, cond, std, warned, spread, fails = [], [], [], 0, [], 0
    for seed in range(n_trials):
        R, t = synthetic_pivot_poses(TIP, PIVOT, seed=1000 + seed, **kw)
        try:
            r = pivot_calibration(R, t)
        except ValueError:
            fails += 1
            continue
        err.append(np.linalg.norm(r.p_tool0_tip - TIP) * 1e3)
        cond.append(r.condition_number)
        std.append(np.linalg.norm(r.std_tool0_tip) * 1e3)
        spread.append(r.rotation_spread_deg)
        warned += bool(r.warnings)
    err = np.array(err)
    return {
        **{k: kw[k] for k in ('n_poses', 'max_tilt_deg', 'max_spin_deg')},
        'sigma_t_mm': kw['sigma_t'] * 1e3, 'sigma_r_deg': kw['sigma_r_deg'], 'sigma_pivot_mm': kw['sigma_pivot'] * 1e3,
        'trials': n_trials, 'rank_deficient': fails,
        'err_mean_mm': err.mean(), 'err_median_mm': np.median(err), 'err_p95_mm': np.percentile(err, 95),
        'err_rms_mm': np.sqrt(np.mean(err ** 2)), 'pred_std_rms_mm': np.sqrt(np.mean(np.square(std))),
        'cond_median': np.median(cond), 'rot_spread_median_deg': np.median(spread), 'warned_frac': warned / len(err),
    }


def write_csv(name: str, rows: list[dict]) -> None:
    with open(OUT / name, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()})


def plot(rows, x, xlabel, name, title, logx=False, cond=False):
    xs = [r[x] for r in rows]
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.plot(xs, [r['err_mean_mm'] for r in rows], 'o-', label='mean tip error')
    ax.plot(xs, [r['err_p95_mm'] for r in rows], 's--', label='95th percentile')
    ax.plot(xs, [r['pred_std_rms_mm'] for r in rows], '^:', label='predicted 1-sigma (norm, RMS)')
    ax.set_xlabel(xlabel)
    ax.set_ylabel('tip position error (mm)')
    if logx:
        ax.set_xscale('log')
    ax.grid(alpha=0.3)
    if cond:
        ax2 = ax.twinx()
        ax2.plot(xs, [r['cond_median'] for r in rows], 'k.-', alpha=0.5, label='condition number (median)')
        ax2.set_ylabel('condition number of A')
        ax2.set_yscale('log')
        ax2.axhline(20, color='k', ls=':', lw=0.8)
        ax2.legend(loc='center right', fontsize=8)
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'SYNTHETIC - {title}', fontsize=10)
    fig.tight_layout()
    fig.savefig(PLOTS / name, dpi=130)
    plt.close(fig)


def rank_study() -> list[dict]:
    """Singular values of A for: two-axis tilts (nominal), one tilt axis only, spin only."""
    cases = {
        'nominal (random tilt axes + spin)': dict(),
        'tilt about tool x only, no spin': dict(tilt_axes=[[1, 0, 0]], max_spin_deg=0.0),
        'spin about tool z only (no tilt)': dict(max_tilt_deg=0.0),
        'small tilts 3 deg, spin 3 deg': dict(max_tilt_deg=3.0, max_spin_deg=3.0),
    }
    rows, fig, ax = [], *plt.subplots(figsize=(6, 4))
    for label, extra in cases.items():
        kw = {**BASE, **extra, 'sigma_t': 0.0, 'sigma_r_deg': 0.0, 'sigma_pivot': 0.0}
        R, t = synthetic_pivot_poses(TIP, PIVOT, seed=7, **kw)
        A = np.zeros((3 * len(R), 6))
        for i in range(len(R)):
            A[3 * i:3 * i + 3, :3], A[3 * i:3 * i + 3, 3:] = R[i], -np.eye(3)
        sv = np.linalg.svd(A, compute_uv=False)
        rank = int(np.sum(sv > sv[0] * 1e-10))
        try:
            pivot_calibration(R, t)
            accepted = 'accepted'
        except ValueError as e:
            accepted = f'refused: {e}'
        rows.append({'case': label, 'rank': rank, 'sv_min': sv[-1], 'sv_max': sv[0],
                     'condition': sv[0] / sv[-1] if sv[-1] > 1e-12 else float('inf'), 'solver': accepted,
                     'singular_values': ' '.join(f'{s:.3e}' for s in sv)})
        ax.semilogy(range(1, 7), np.maximum(sv, 1e-17), 'o-', label=f'{label} (rank {rank})')
    ax.set_xlabel('singular value index')
    ax.set_ylabel('singular value of A (noise-free)')
    ax.set_title('SYNTHETIC - rank of the stacked pivot system', fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(PLOTS / 'rank_singular_values.png', dpi=130)
    plt.close(fig)
    return rows


def main() -> None:
    PLOTS.mkdir(exist_ok=True)
    tilt = [run({'max_tilt_deg': a, 'max_spin_deg': a}) for a in (3, 5, 10, 20, 30, 45)]
    tilt.append(run({}))  # nominal 30 / 45
    write_csv('sweep_tilt.csv', tilt)
    plot(tilt[:-1], 'max_tilt_deg', 'max tilt = max spin (deg)', 'sweep_tilt.png',
         'error vs rotation range (12 poses)', cond=True)

    noise = [run({'sigma_t': s * 1e-3}) for s in (0.02, 0.05, 0.1, 0.2, 0.5, 1.0)]
    write_csv('sweep_position_noise.csv', noise)
    plot(noise, 'sigma_t_mm', 'flange position noise sigma_t (mm per axis)', 'sweep_position_noise.png',
         'error vs flange position noise', logx=True)

    rot = [run({'sigma_r_deg': s}) for s in (0.0, 0.01, 0.02, 0.05, 0.1, 0.2)]
    write_csv('sweep_rotation_noise.csv', rot)
    plot(rot, 'sigma_r_deg', 'flange orientation noise sigma_r (deg per axis)', 'sweep_rotation_noise.png',
         'error vs flange orientation noise')

    divot = [run({'sigma_pivot': s * 1e-3}) for s in (0.0, 0.05, 0.1, 0.2, 0.5)]
    write_csv('sweep_divot_play.csv', divot)
    plot(divot, 'sigma_pivot_mm', 'tip play in the divot sigma_pivot (mm per axis)', 'sweep_divot_play.png',
         'error vs tip play in the divot')

    npos = [run({'n_poses': n}) for n in (4, 6, 8, 12, 20, 30)]
    write_csv('sweep_n_poses.csv', npos)
    plot(npos, 'n_poses', 'number of poses', 'sweep_n_poses.png', 'error vs number of poses')

    write_csv('rank_study.csv', rank_study())
    print('wrote', OUT)


if __name__ == '__main__':
    main()
