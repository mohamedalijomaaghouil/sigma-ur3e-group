"""Plots of the committed SYNTHETIC experiment experiments/tcp/2026-11-26_pivot_synthetic (review, 2026-11-26).

Reads only the committed residuals.csv and metrics.json of this folder; computes nothing new.
    python3 -B experiments/tcp/2026-11-26_pivot_synthetic/plot_synthetic_experiment.py
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

exp = Path(__file__).resolve().parent
out = exp / 'plots'
out.mkdir(exist_ok=True)
rows = list(csv.DictReader(open(exp / 'residuals.csv')))
a = [r for r in rows if r['set'] == 'poses_A']
b = [r for r in rows if r['set'] == 'poses_B']
m = {x['role']: x['metrics'] for x in json.load(open(exp / 'metrics.json'))['methods']}

fig, ax = plt.subplots(1, 2, figsize=(10, 4))
ids = [int(r['pose_id']) for r in a]
ax[0].bar([i - 0.2 for i in ids], [float(r['norm_mm']) for r in a], 0.4, label='fit residual |e_i|')
ax[0].bar([i + 0.2 for i in ids], [float(r['loo_mm']) for r in a], 0.4, label='leave-one-out error')
ax[0].set_xlabel('pose id (set A, fit)'); ax[0].set_ylabel('mm'); ax[0].legend(fontsize=8); ax[0].grid(alpha=0.3)
ax[0].set_title(f"SYNTHETIC set A: RMSE {m['primary']['fit_spread_rms_mm']} mm, LOO {m['primary']['loo_rmse_mm']} mm", fontsize=9)
ax[1].bar([int(r['pose_id']) for r in b], [float(r['norm_mm']) for r in b], 0.6, color='tab:green')
ax[1].set_xlabel('pose id (set B, independent validation)'); ax[1].set_ylabel('distance of pivot-estimated tip from centroid (mm)')
ax[1].set_title(f"SYNTHETIC set B: pivot {m['primary']['validation_spread_rms_mm']} mm RMS vs default TCP {m['reference']['validation_spread_rms_mm']} mm", fontsize=9)
ax[1].grid(alpha=0.3)
fig.tight_layout(); fig.savefig(out / 'synthetic_experiment_residuals.png', dpi=130)

fig, ax = plt.subplots(figsize=(5, 4))
labels = ['fit spread (A)', 'validation spread (B)']
p = [m['primary']['fit_spread_rms_mm'], m['primary']['validation_spread_rms_mm']]
d = [m['reference']['fit_spread_rms_mm'], m['reference']['validation_spread_rms_mm']]
ax.bar([0 - 0.2, 1 - 0.2], p, 0.4, label='pivot estimate (primary)')
ax.bar([0 + 0.2, 1 + 0.2], d, 0.4, label='synthetic default TCP (offset 1.8 mm)')
ax.set_xticks([0, 1]); ax.set_xticklabels(labels); ax.set_ylabel('RMS spread of tool point (mm)')
ax.set_title('SYNTHETIC: candidate TCPs on the same poses', fontsize=10); ax.legend(fontsize=8); ax.grid(alpha=0.3)
fig.tight_layout(); fig.savefig(out / 'synthetic_experiment_candidates.png', dpi=130)
print('wrote', out)
