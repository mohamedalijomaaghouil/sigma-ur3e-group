"""B01 live validation of cap detection method A: metrics per condition, A0/A1/A2 on the same raw images, plots,
failure cases. Raw data: data/perception/2026-12-01_B01_A2_validation (D2 datasets written by hsv_tuner session mode).

  python3 analyse.py            (needs the ur3e_perception workspace sourced)

A2 is the validated configuration (parameters locked during recording: each dataset's detector_params.yaml).
A0/A1 are re-run offline on the same raw images with the same profile and only `recovery` changed (reference).
"Correct" frame: cap present -> exactly one detection; cap absent -> no detection.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from ur3e_perception.core.cap_eval import METHODS, evaluate, load_images  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RAW = REPO / 'data' / 'perception' / '2026-12-01_B01_A2_validation'
OUT = HERE / 'results'
METHOD_LIST = ['A0', 'A1', 'A2']
COLORS = {'A0': '#257de0', 'A1': '#f47230', 'A2': '#00b894'}       # validated categorical slots 1-3 (fixed order)
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'


def load_log():
    with (RAW / 'session_log.csv').open() as f:
        rows = list(csv.DictReader(f))
    latest = {}
    for r in rows:                                    # last take of each condition
        latest[r['condition']] = r
    return [latest[k] for k in sorted(latest)]


def stamps(ds: Path):
    with (ds / 'frames.csv').open() as f:
        return {Path(r['file']).name: float(r['stamp']) for r in csv.DictReader(f)}


def cond_metrics(rows, cap_present, st):
    n = len(rows)
    acc = np.array([r['n_accepted'] for r in rows])
    ms = np.array([r['processing_ms'] for r in rows])
    m = dict(frames=n, processing_ms_p50=float(np.median(ms)), processing_ms_p95=float(np.percentile(ms, 95)))
    if cap_present:
        m.update(correct=int((acc == 1).sum()), single=int((acc == 1).sum()), multiple=int((acc >= 2).sum()),
                 missed=int((acc == 0).sum()))
        sc = [r['best_score'] for r in rows if r['best_score'] is not None]
        rec = [r.get('m_recovered_frac') for r in rows if r.get('m_recovered_frac') is not None]
        m.update(score_median=float(np.median(sc)) if sc else None,
                 recovered_frac_median=float(np.median(rec)) if rec else None,
                 recovered_frac_max=float(np.max(rec)) if rec else None)
    else:
        t = np.array([st[r['image']] for r in rows])
        half = t.min() + (t.max() - t.min()) / 2
        first = [r for r, ti in zip(rows, t) if ti < half]
        second = [r for r, ti in zip(rows, t) if ti >= half]
        m.update(correct=int((acc == 0).sum()), false_positive_frames=int((acc >= 1).sum()),
                 fp_first_half_empty=sum(r['n_accepted'] >= 1 for r in first), frames_first_half=len(first),
                 fp_second_half_distractors=sum(r['n_accepted'] >= 1 for r in second), frames_second_half=len(second))
    m['correct_rate'] = m['correct'] / n
    return m


def centroid_jitter(rows):
    c = np.array([[r['center_u'], r['center_v']] for r in rows if r['n_accepted'] == 1])
    return float(np.linalg.norm(c.std(0))) if len(c) > 2 else None


def style(ax):
    ax.spines[['top', 'right']].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.yaxis.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def main():
    OUT.mkdir(exist_ok=True)
    (OUT / 'per_image').mkdir(exist_ok=True)
    (OUT / 'plots').mkdir(exist_ok=True)
    fail_dir = OUT / 'failures'
    fail_dir.mkdir(exist_ok=True)
    log = load_log()
    table, summary, per_rows = [], {}, {}
    for e in log:
        ds = RAW / f"{e['dataset']}_raw"
        params = ds / 'detector_params.yaml'
        items = load_images(ds)
        st = stamps(ds)
        cap = e['cap_present'] == '1'
        for meth in METHOD_LIST:
            rows = evaluate(items, meth, str(params))
            per_rows[(e['condition'], meth)] = rows
            keys = list(dict.fromkeys(k for r in rows for k in r))
            with (OUT / 'per_image' / f"{e['condition']}_{e['name']}_{meth}.csv").open('w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)
            m = cond_metrics(rows, cap, st)
            if e['condition'] in ('c01', 'c04'):
                m['centroid_jitter_px'] = centroid_jitter(rows)
            summary.setdefault(e['condition'], {'name': e['name'], 'cap_present': cap, 'dataset': e['dataset'],
                                                'params_sha256': e['params_sha256']})[meth] = m
            table.append(dict(condition=e['condition'], name=e['name'], method=meth, **m))
        # failure cases for A2 (validated configuration): up to 3 per type
        rows = per_rows[(e['condition'], 'A2')]
        kinds = {'missed': [r for r in rows if cap and r['n_accepted'] == 0],
                 'multiple': [r for r in rows if cap and r['n_accepted'] >= 2],
                 'false_positive': [r for r in rows if not cap and r['n_accepted'] >= 1]}
        by_name = {it.name: it for it in items}
        for kind, rs in kinds.items():
            for r in rs[:: max(1, len(rs) // 3)][:3]:
                out = METHODS['A2'](by_name[r['image']].image, str(params))
                vis = out.overlay.copy()
                cv2.putText(vis, f"{e['condition']} {e['name']} {r['image']} A2: {kind} ({r['n_accepted']} det)",
                            (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)
                cv2.imwrite(str(fail_dir / f"{e['condition']}_{kind}_{Path(r['image']).stem}.jpg"), vis,
                            [cv2.IMWRITE_JPEG_QUALITY, 88])
    # tables
    keys = list(dict.fromkeys(k for r in table for k in r))
    with (OUT / 'per_condition_metrics.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(table)
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1))
    md = ['| Condition | Frames | A0 correct | A1 correct | A2 correct | A2 multiple | A2 missed / FP | A2 time p50 / p95 [ms] |',
          '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for c, s in summary.items():
        a2 = s['A2']
        bad = f"{a2['false_positive_frames']} FP (empty {a2['fp_first_half_empty']}/{a2['frames_first_half']}, distractors {a2['fp_second_half_distractors']}/{a2['frames_second_half']})" \
            if not s['cap_present'] else f"{a2['missed']} missed"
        md.append(f"| {c} {s['name']} | {a2['frames']} | " + ' | '.join(f"{100 * s[m]['correct_rate']:.0f} %" for m in METHOD_LIST)
                  + f" | {a2.get('multiple', '-')} | {bad} | {a2['processing_ms_p50']:.1f} / {a2['processing_ms_p95']:.1f} |")
    (OUT / 'per_condition_table.md').write_text('\n'.join(md) + '\n')
    # plot 1: correct-frame rate by condition, grouped by method
    conds = list(summary)
    x = np.arange(len(conds))
    wbar = 0.26
    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=130)
    for i, m in enumerate(METHOD_LIST):
        vals = [100 * summary[c][m]['correct_rate'] for c in conds]
        bars = ax.bar(x + (i - 1) * (wbar + 0.01), vals, wbar, color=COLORS[m], label=m, edgecolor='white', linewidth=1)
        if m == 'A2':
            for b, v in zip(bars, vals):
                ax.text(b.get_x() + b.get_width() / 2, v + 1.5, f'{v:.0f}', ha='center', va='bottom', fontsize=8, color=TEXT)
    ax.set_xticks(x, [f"{c}\n{summary[c]['name']}" for c in conds], fontsize=8.5, color=TEXT2)
    ax.set_ylim(0, 112)
    ax.set_ylabel('correct frames [%]', color=TEXT2, fontsize=9)
    ax.set_title('Cap detection method A on bottle B01 - correct frames per condition\n'
                 '(cap present: exactly one detection; c09 cap absent: no detection)', color=TEXT, fontsize=10.5, loc='left')
    style(ax)
    ax.legend(frameon=False, ncol=3, loc='lower right', bbox_to_anchor=(1.0, 1.0), fontsize=9, labelcolor=TEXT)
    fig.tight_layout()
    fig.savefig(OUT / 'plots' / 'correct_rate_by_condition.png')
    plt.close(fig)
    # plot 2: c08 motion trajectory (A2 centroid u, v over time)
    if ('c08', 'A2') in per_rows:
        e8 = next(e for e in log if e['condition'] == 'c08')
        st8 = stamps(RAW / f"{e8['dataset']}_raw")
        rows = per_rows[('c08', 'A2')]
        t0 = min(st8.values())
        t = np.array([st8[r['image']] - t0 for r in rows])
        ok = np.array([r['n_accepted'] == 1 for r in rows])
        u = np.array([r['center_u'] if r['center_u'] is not None else np.nan for r in rows], float)
        v = np.array([r['center_v'] if r['center_v'] is not None else np.nan for r in rows], float)
        fig, axs = plt.subplots(2, 1, figsize=(9, 4.6), dpi=130, sharex=True)
        for ax, y, lab in ((axs[0], u, 'u [px]'), (axs[1], v, 'v [px]')):
            ax.plot(t, y, color=COLORS['A2'], lw=2, marker='o', ms=3)
            if (~ok).any():
                ax.plot(t[~ok], np.nan_to_num(y[~ok]), 'x', color='#dc3c3d', ms=8, label='not exactly one detection')
                ax.legend(frameon=False, fontsize=8)
            ax.set_ylabel(lab, color=TEXT2, fontsize=9)
            style(ax)
        axs[1].set_xlabel('time [s]', color=TEXT2, fontsize=9)
        dt = np.diff(np.sort(t))
        axs[0].set_title(f"c08 motion, A2 region centroid ({ok.sum()}/{len(ok)} frames with one detection, "
                         f"frame interval median {1e3 * np.median(dt):.0f} ms, max gap {1e3 * dt.max():.0f} ms)",
                         color=TEXT, fontsize=10, loc='left')
        fig.tight_layout()
        fig.savefig(OUT / 'plots' / 'c08_motion_centroid.png')
        plt.close(fig)
    # plot 3: processing time per method (all frames), one axis
    fig, ax = plt.subplots(figsize=(6.5, 3.6), dpi=130)
    data = [[r['processing_ms'] for c in conds for r in per_rows[(c, m)]] for m in METHOD_LIST]
    bp = ax.boxplot(data, labels=METHOD_LIST, showfliers=True, patch_artist=True, widths=0.5,
                    medianprops=dict(color=TEXT, lw=1.5), flierprops=dict(marker='.', ms=3, markeredgecolor=TEXT2))
    for patch, m in zip(bp['boxes'], METHOD_LIST):
        patch.set_facecolor(COLORS[m])
        patch.set_edgecolor('white')
    for i, d in enumerate(data, 1):
        ax.text(i + 0.3, np.median(d), f'p50 {np.median(d):.1f}\np95 {np.percentile(d, 95):.1f}', fontsize=7.5,
                color=TEXT, va='center')
    ax.set_ylabel('processing time per frame [ms]', color=TEXT2, fontsize=9)
    ax.set_title(f'Method A processing time, 640x480, all B01 frames (n = {len(data[0])})', color=TEXT, fontsize=10, loc='left')
    style(ax)
    fig.tight_layout()
    fig.savefig(OUT / 'plots' / 'processing_time.png')
    plt.close(fig)
    print((OUT / 'per_condition_table.md').read_text())
    print('failure cases:', len(list(fail_dir.glob('*.jpg'))))


if __name__ == '__main__':
    main()
