"""Analyse one PBVS dry-run recording (no robot command): rates, timing, twist-vs-error consistency, target loss.
  python3 analyse.py run_live1
Writes run_*/metrics.json and run_*/timeline.png.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

RUN = Path(__file__).resolve().parent / sys.argv[1]
# raw CSVs are moved to data/ (not in git) after a run; read them from there if they are not next to the run
SRCDIR = RUN if (RUN / 'pbvs.csv').exists() else RUN.parents[3] / 'data' / 'pbvs' / '2026-11-30_pbvs_dry_run_runs' / RUN.name
d = pd.read_csv(SRCDIR / 'pbvs.csv')
p = pd.read_csv(SRCDIR / 'poses.csv')
t0 = d.t.iloc[0]
d['tr'] = d.t - t0
cd = np.diff(d.t.values)
pa = d.pose_age_ms.dropna()
m = {'run': RUN.name, 'duration_s': round(float(d.tr.iloc[-1]), 1),
     'control_hz': round((len(d) - 1) / float(d.tr.iloc[-1]), 2),
     'control_dt_ms': {'p99': round(1e3 * float(np.percentile(cd, 99)), 1), 'max': round(1e3 * float(cd.max()), 1)},
     'perception_hz': round((len(p) - 1) / float(p.stamp_s.iloc[-1] - p.stamp_s.iloc[0]), 2),
     'images_valid_pct': round(100 * float((p.valid == 1).mean()), 1),
     'pose_age_ms': {'median': round(float(pa.median()), 1), 'p95': round(float(pa.quantile(.95)), 1), 'max': round(float(pa.max()), 1)},
     'status_pct': {k: round(v, 2) for k, v in (100 * d.status.value_counts(normalize=True)).items()},
     'stop_reason_rows': d.stop_reason.fillna('').value_counts().to_dict()}
tr = d[d.status == 'TRACKING_PBVS']
law = {}
for v, e, s in (('vx', 'ex_mm', 1e3), ('vy', 'ey_mm', 1e3), ('vz', 'ez_mm', 1e3)):
    law[f'{v}/{e}'] = dict(corr=round(float(np.corrcoef(tr[v], tr[e])[0, 1]), 4), ratio=round(float((tr[v] * s / tr[e]).median()), 3),
                           sign_agree_pct=round(100 * float((np.sign(tr[v]) == np.sign(tr[e])).mean()), 1))
law['wz/yaw'] = dict(corr=round(float(np.corrcoef(tr.wz, tr.yaw_deg)[0, 1]), 4),
                     ratio=round(float((np.degrees(tr.wz) / tr.yaw_deg).median()), 3))
m['twist_vs_error_when_tracking'] = law
m['error_ranges'] = {c: [round(float(d[c].min()), 1), round(float(d[c].max()), 1)] for c in ('ex_mm', 'ey_mm', 'ez_mm', 'tilt_deg', 'yaw_deg')}
p['inv'] = (p.valid == 0).astype(int)
g = (p.inv != p.inv.shift()).cumsum()
runs = p.groupby(g).agg(inv=('inv', 'first'), a=('stamp_s', 'min'), b=('stamp_s', 'max'), n=('stamp_s', 'size'))
events = []
for _, r in runs[(runs.inv == 1) & (runs.n >= 5)].iterrows():
    after = d[d.t >= r.a]
    w = after[after.status.str.startswith('WATCHDOG')]
    back = d[(d.t > r.b) & d.status.isin(['TRACKING_PBVS', 'ALIGNED'])].t
    during = d[(d.t >= (w.t.iloc[0] if len(w) else r.a)) & (d.t <= r.b)]
    events.append(dict(t_s=[round(r.a - t0, 2), round(r.b - t0, 2)], invalid_images=int(r.n),
                       reasons=p[(p.stamp_s >= r.a) & (p.stamp_s <= r.b)].reasons.value_counts().head(2).to_dict(),
                       stop_after_ms=round(1e3 * (w.t.iloc[0] - r.a), 1) if len(w) else None,
                       max_twist_during=float(during[['vx', 'vy', 'vz', 'wx', 'wy', 'wz']].abs().values.max()) if len(during) else None,
                       tracking_again_after_ms=round(1e3 * (back.iloc[0] - r.b), 1) if len(back) else None))
m['target_loss_events'] = events
(RUN / 'metrics.json').write_text(json.dumps(m, indent=1))

fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
for c, col in (('ex_mm', 'C0'), ('ey_mm', 'C1'), ('ez_mm', 'C2')):
    ax[0].plot(d.tr, d[c], color=col, lw=0.8, label=c)
ax[0].set(ylabel='[mm]', title=f'{RUN.name}: PBVS dry run on the D435 (no robot command); errors to t* = [0, 0, 200] mm')
ax[1].plot(d.tr, d.tilt_deg, 'C3', lw=0.8, label='tilt')
ax[1].plot(d.tr, d.yaw_deg, 'C4', lw=0.8, label='yaw')
ax[1].set(ylabel='[deg]')
for i, a in enumerate('xyz'):
    ax[2].plot(d.tr, 1e3 * d[f'v{a}'], color=f'C{i}', lw=0.8, label=f'v{a} [mm/s]')
ax[2].plot(d.tr, np.degrees(d.wz), 'C4', lw=0.8, label='ωz [deg/s]')
ax[2].set(ylabel='computed twist')
codes = {'TRACKING_PBVS': 2, 'ALIGNED': 3, 'WATCHDOG_DECEL': 1, 'WATCHDOG_HOLD': 0}
ax[3].plot(d.tr, d.status.map(codes), 'k.', ms=1)
ax[3].set(yticks=list(codes.values()), yticklabels=list(codes.keys()), xlabel='t [s]')
for e in events:
    for x in ax:
        x.axvspan(*e['t_s'], color='0.85', zorder=0)
for x in ax[:3]:
    x.grid(alpha=0.3)
    x.legend(fontsize=7, loc='upper right')
fig.tight_layout()
fig.savefig(RUN / 'timeline.png', dpi=110)
print(json.dumps(m, indent=1))
