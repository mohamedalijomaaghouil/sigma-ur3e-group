"""Plots and metrics.json for the synthetic pose experiment (run run_experiment.py first)."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = Path(__file__).resolve().parent
P = HERE / 'plots'
C = {'ippe_square': '#1f77b4', 'ippe_square_lm': '#2ca02c', 'iterative': '#ff7f0e'}
TAG = ' — SYNTHETIC (marker 0.05 m, f = 600 px)'


def q(x, p):
    return x.quantile(p)


a = pd.read_csv(HERE / 'accuracy.csv')
a = a[a.detected == 1]
fig, ax = plt.subplots(2, 2, figsize=(11, 7))
for col, sweep, xl in [(0, 'distance', 'distance [m]'), (1, 'viewing_angle', 'viewing angle [deg]')]:
    for m in ('ippe_square', 'ippe_square_lm', 'iterative'):
        g = a[(a.sweep == sweep) & (a.method == m)].groupby('level')
        for row, key, yl in [(0, 't_err_mm', 'translation error [mm]'), (1, 'rot_err_deg', 'rotation error [deg]')]:
            med, lo, hi = g[key].median(), g[key].apply(q, p=0.25), g[key].apply(q, p=0.95)
            ax[row, col].plot(med.index, med.values, 'o-', color=C[m], label=f'{m} median')
            ax[row, col].fill_between(med.index, lo.values, hi.values, color=C[m], alpha=0.15)
            ax[row, col].set_ylabel(yl)
            ax[row, col].set_xlabel(xl)
            ax[row, col].set_yscale('log')
            ax[row, col].grid(alpha=0.3, which='both')
ax[0, 0].legend()
fig.suptitle('Pose accuracy: IPPE_SQUARE, IPPE_SQUARE + LM, ITERATIVE (band: 25th–95th percentile)' + TAG, fontsize=10)
fig.tight_layout()
fig.savefig(P / 'accuracy.png', dpi=130)
plt.close(fig)

mall = pd.read_csv(HERE / 'ambiguity_map.csv')
fig, axes = plt.subplots(2, 4, figsize=(15, 7.2))
for row, meth in enumerate(('ippe_square', 'ippe_square_lm')):
  m = mall[mall.method == meth]
  ax = axes[row]
  for k, (col, title) in enumerate([('flip_rate', 'best-by-reprojection is the wrong flip'), ('ambiguous_rate', 'flagged ambiguous'),
                                  ('invalid_rate', 'reported invalid'), ('accepted_wrong_rate', 'accepted but > 5° off')]):
      t = m.pivot(index='distance_m', columns='view_deg', values=col)
      im = ax[k].imshow(t.values, vmin=0, vmax=1, cmap='viridis', aspect='auto', origin='lower')
      ax[k].set_xticks(range(len(t.columns)))
      ax[k].set_xticklabels([f'{v:g}' for v in t.columns], fontsize=7)
      ax[k].set_yticks(range(len(t.index)))
      ax[k].set_yticklabels([f'{v:g} m\n({600 * 0.05 / v:.0f} px)' for v in t.index], fontsize=7)
      ax[k].set_xlabel('viewing angle [deg]')
      ax[k].set_title(f'{meth}: {title}', fontsize=8)
      for i in range(t.shape[0]):
          for j in range(t.shape[1]):
              ax[k].text(j, i, f'{t.values[i, j]:.2f}', ha='center', va='center', fontsize=6,
                         color='w' if t.values[i, j] < 0.6 else 'k')
fig.colorbar(im, ax=axes, fraction=0.015)
fig.suptitle('Planar ambiguity (IPPE), corner noise 0.2 px, 200 trials per cell' + TAG, fontsize=10)
fig.savefig(P / 'ambiguity_map.png', dpi=130, bbox_inches='tight')
plt.close(fig)

o = pd.read_csv(HERE / 'occlusion.csv')
o = o[o.detected == 1]
g = o.groupby('fraction')
fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
ax[0].plot(g.t_err_mm.median(), 'o-', label='translation error [mm] (median)')
ax[0].plot(g.rot_err_deg.median(), 's-', label='rotation error [deg] (median)')
ax[0].plot(g.rms_px.median(), '^-', label='reprojection RMS [px] (median)')
ax[0].set_xlabel('corner occlusion (fraction of the side)')
ax[0].set_yscale('log')
ax[0].legend(fontsize=8)
ax[0].grid(alpha=0.3, which='both')
bad = o[o.bad == 1].groupby('fraction')
x = np.array(sorted(o[o.bad == 1].fraction.unique()))
w = 0.012
ax[1].bar(x - w, bad.rej_reprojection.mean().reindex(x), w, label='reprojection check')
ax[1].bar(x, bad.rej_edge.mean().reindex(x), w, label='edge support check')
ax[1].bar(x + w, 1 - bad.valid.mean().reindex(x), w, label='any check (pose invalid)')
ax[1].set_ylim(0, 1.05)
ax[1].set_xlabel('corner occlusion (fraction of the side)')
ax[1].set_ylabel('fraction of BAD poses rejected')
ax[1].legend(fontsize=8)
ax[1].grid(axis='y', alpha=0.3)
fig.suptitle('Partial occlusion: bad pose = > 3 mm or > 2° error' + TAG, fontsize=10)
fig.tight_layout()
fig.savefig(P / 'occlusion.png', dpi=130)
plt.close(fig)

s = pd.read_csv(HERE / 'sequence.csv')
fig, ax = plt.subplots(2, 1, figsize=(11, 4.5), sharex=True)
colours = {'normal': '#cfe8cf', 'hidden': '#f4c7c3', 'corner_occluded': '#fde0b2', 'outlier_corner': '#d0c4f0'}
for a_ in ax:
    for ev, col in colours.items():
        for f in s[s.event == ev].frame:
            a_.axvspan(f / 60 - 0.5 / 60, f / 60 + 0.5 / 60, color=col, lw=0)
ax[0].step(s.t_s, s.valid, where='mid', color='k')
ax[0].set_yticks([0, 1])
ax[0].set_yticklabels(['invalid', 'valid'])
ax[0].set_title('Sequence at 60 Hz: background = event (green normal, red hidden, orange corner occluded, '
                'purple outlier corner)', fontsize=9)
err = pd.to_numeric(s.t_err_mm, errors='coerce')
ax[1].plot(s.t_s, err, '.', ms=3)
ax[1].set_ylabel('translation error of\npublished pose [mm]')
ax[1].set_xlabel('time [s]')
fig.tight_layout()
fig.savefig(P / 'sequence.png', dpi=130)
plt.close(fig)

fl = pd.read_csv(HERE / 'filters.csv')
fig, ax = plt.subplots(1, 2, figsize=(12, 4))
truth = np.load(HERE / '_trace_truth.npy')
tt = np.arange(len(truth)) / 60
for name in ('none', 'ema', 'window', 'one_euro'):
    f = HERE / f'_trace_{name}.npy'
    if f.exists():
        ax[0].plot(tt, truth + np.load(f), lw=1, label={'none': 'raw', 'ema': 'EMA α=0.3', 'window': 'window N=5',
                                                       'one_euro': 'one-euro (1 Hz, β_t 50)'}[name])
ax[0].plot(tt, truth, 'k--', lw=1, label='truth')
ax[0].set_xlim(2.5, 4.5)
ax[0].set_xlabel('time [s]')
ax[0].set_ylabel('x [mm]')
ax[0].legend(fontsize=8)
ax[0].set_title('start of the ramp (5 cm/s)', fontsize=9)
for _, r in fl.iterrows():
    ax[1].plot(r.ramp_lag_ms, r.static_std_x_mm, 'o')
    ax[1].annotate(f"{r['filter']} {r['params'].replace('min_cutoff_hz', 'fc').replace('{', '').replace('}', '')}",
                   (r.ramp_lag_ms, r.static_std_x_mm), fontsize=6)
ax[1].set_xlabel('lag on a 5 cm/s ramp [ms]')
ax[1].set_ylabel('static jitter, std of x [mm]')
ax[1].grid(alpha=0.3)
fig.suptitle('Temporal filters: smoothing vs lag (corner noise 0.15 px, 60 Hz)' + TAG, fontsize=10)
fig.tight_layout()
fig.savefig(P / 'filters.png', dpi=130)
plt.close(fig)


def summ(df, by):
    out = []
    for key, gg in df.groupby(by):
        out.append({'level': key[0] if isinstance(key, tuple) else key, **{
            k: round(float(v), 4) for k, v in dict(
                t_err_mm_median=gg.t_err_mm.median(), t_err_mm_p95=gg.t_err_mm.quantile(.95),
                rot_err_deg_median=gg.rot_err_deg.median(), rot_err_deg_p95=gg.rot_err_deg.quantile(.95)).items()}})
    return out


ip = a[a.method == 'ippe_square_lm']
metrics = {
    'schema_version': 1, 'subsystem': 'pose_estimation', 'experiment_id': HERE.name, 'data_kind': 'synthetic',
    'validation_level': 'offline', 'date': '2026-11-30',
    'primary_method': 'ippe_square_lm',
    'accuracy': {f'{sw}_{m}': summ(a[(a.sweep == sw) & (a.method == m)], ['level', 'method'])
                 for sw in ('distance', 'viewing_angle') for m in ('ippe_square', 'ippe_square_lm', 'iterative')},
    'validity_rate_primary': {sw: ip[ip.sweep == sw].groupby('level').valid.mean().round(3).to_dict()
                           for sw in ('distance', 'viewing_angle')},
    'ambiguity_map': mall.round(4).to_dict(orient='records'),
    'occlusion': {
        'per_fraction': g[['t_err_mm', 'rot_err_deg', 'rms_px', 'edge_support', 'valid']].median().round(4)
        .reset_index().to_dict(orient='records'),
        'bad_poses': int(o.bad.sum()),
        'bad_caught_by_reprojection': round(float(o[o.bad == 1].rej_reprojection.mean()), 3),
        'bad_caught_by_edge_support': round(float(o[o.bad == 1].rej_edge.mean()), 3),
        'bad_caught_by_any': round(float(1 - o[o.bad == 1].valid.mean()), 3),
        'good_poses_falsely_rejected': round(float(1 - o[o.bad == 0].valid.mean()), 3)},
    'sequence': s.groupby('event').valid.agg(['size', 'mean']).rename(columns={'size': 'frames', 'mean': 'valid_rate'})
    .reset_index().to_dict(orient='records'),
    'filters': fl.drop(columns=['settle_frames']).round(4).to_dict(orient='records'),
    'timing_us': pd.read_csv(HERE / 'timing.csv').round(1).to_dict(orient='records'),
}
(HERE / 'metrics.json').write_text(json.dumps(metrics, indent=1))
print('plots and metrics written')
