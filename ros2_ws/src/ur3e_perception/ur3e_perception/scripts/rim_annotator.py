"""Manual rim annotation (reference annotations WITH uncertainty, not exact ground truth). No ROS.

  ros2 run ur3e_perception rim_annotator --frames <frames.yaml> --out <rim_labels.yaml> [--scale 2]

frames.yaml:  {data_root: <dir>, frames: [{dataset: <D2 dataset folder name>, image: 000012.png, note: ...}, ...]}
Output (merged, resumable), keyed like cap_eval's external labels:
  <dataset>: {<image>: {rim_visibility: full|partial|unidentifiable, rim_confidence: high|medium|low,
                        rim_ellipse: [cx, cy, a, b, theta], rim_points_clicked: [[u, v], ...], rim_fit_rms_px,
                        rim_param_std: [cx, cy, a, b, theta] (bootstrap over the clicks), annotator, annotated, tool}}
'unidentifiable' stores NO ellipse (never force one). Ellipse convention: core/ellipse.py.

Mouse: left click = add a point ON the rim (the boundary of the cap's top face), right click = remove the last one.
Keys:  v = visibility (full -> partial -> unidentifiable)   1/2/3 = confidence high/medium/low
       z = zoom inset on/off   c = clear points   Enter or n = save + next   b = back   s = skip (no label)   q = quit
Minimum points: 8 for a 'full' rim, 6 for 'partial' (click only where the rim is really visible; the fit
reconstructs the hidden part). Each click is coloured by its distance to the fit (red ok, ORANGE > 2 px: likely a stray
click). Parameter uncertainty (bootstrap) only with >= 8 points.
--review: walk through ALL frames with the saved clicks preloaded (add points, fix visibility), instead of resuming.
"""
from __future__ import annotations

import argparse
import datetime as dt
from pathlib import Path

import cv2
import numpy as np
import yaml

from ur3e_perception.core import ellipse as E

WIN = 'Rim annotator (click rim points; v visibility, 1/2/3 confidence, Enter save+next, b back, s skip, q quit)'
VIS = ('full', 'partial', 'unidentifiable')
CONF = {ord('1'): 'high', ord('2'): 'medium', ord('3'): 'low'}


MIN_POINTS = {'full': 8, 'partial': 6}


def fit(points):
    if len(points) < 5:
        return None, None, None
    pts = np.asarray(points, np.float32)
    try:
        e = E.from_rotated_rect(cv2.fitEllipseDirect(pts))
    except (cv2.error, ValueError):
        return None, None, None
    rms = float(np.sqrt(np.mean(E.distance(e, pts) ** 2)))
    if len(pts) < 8:
        return e, rms, np.full(5, np.nan)                 # too few points: uncertainty not estimable
    rng = np.random.default_rng(0)
    boots = []
    for _ in range(100):
        idx = rng.integers(0, len(pts), len(pts))
        if len(np.unique(idx)) < 6:
            continue                                      # degenerate resample
        sub = pts[idx]
        try:
            b = E.from_rotated_rect(cv2.fitEllipseDirect(sub))
        except (cv2.error, ValueError):
            continue
        if not (0.5 * e[2] < b[2] < 2 * e[2] and 0.5 * e[3] < b[3] < 2 * e[3]):
            continue                                      # resample fitted something else entirely
        if b[4] - e[4] > np.pi / 2:                     # keep the angle on the same branch as e
            b[4] -= np.pi
        elif e[4] - b[4] > np.pi / 2:
            b[4] += np.pi
        boots.append(b)
    std = np.std(boots, axis=0) if len(boots) > 5 else np.full(5, np.nan)
    return e, rms, std


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frames', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--scale', type=float, default=2.0)
    ap.add_argument('--annotator', default='operator')
    ap.add_argument('--review', action='store_true', help='walk through all frames with saved clicks preloaded')
    a = ap.parse_args(argv)
    spec = yaml.safe_load(Path(a.frames).read_text())
    root = Path(spec['data_root'])
    if not root.is_absolute():
        root = (Path(a.frames).parent / root).resolve()
    frames = spec['frames']
    out = Path(a.out)
    labels = (yaml.safe_load(out.read_text()) or {}) if out.is_file() else {}
    done = lambda f: f['image'] in labels.get(f['dataset'], {})          # noqa: E731
    k = 0 if a.review else next((i for i, f in enumerate(frames) if not done(f)), 0)
    state = dict(points=[], cursor=None, zoom=True)
    sc = a.scale

    def on_mouse(ev, x, y, flags, _):
        state['cursor'] = (x / sc, y / sc)
        if ev == cv2.EVENT_LBUTTONDOWN:
            state['points'].append((x / sc, y / sc))
        elif ev == cv2.EVENT_RBUTTONDOWN and state['points']:
            state['points'].pop()

    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WIN, on_mouse)

    def load(i):
        f = frames[i]
        img = cv2.imread(str(root / f"{f['dataset']}_raw" / 'images' / f['image']))
        if img is None:
            img = cv2.imread(str(root / f['dataset'] / 'images' / f['image']))
        prev = labels.get(f['dataset'], {}).get(f['image'], {})
        state.update(points=[tuple(p) for p in prev.get('rim_points_clicked', [])],
                     vis=prev.get('rim_visibility', 'full'), conf=prev.get('rim_confidence', 'high'))
        return img

    img = load(k)
    while True:
        f = frames[k]
        big = cv2.resize(img, None, fx=sc, fy=sc, interpolation=cv2.INTER_LINEAR)
        e, rms, std = fit(state['points']) if state['vis'] != 'unidentifiable' else (None, None, None)
        if e is not None:
            cv2.polylines(big, [np.round(E.sample(e) * sc * 16).astype(np.int32)], True, (0, 230, 0), 1, cv2.LINE_AA, 4)
        d_pts = E.distance(e, np.asarray(state['points'])) if (e is not None and state['points']) else np.zeros(len(state['points']))
        for (u, v), dp in zip(state['points'], d_pts):
            cv2.circle(big, (int(round(u * sc)), int(round(v * sc))), 4, (0, 140, 255) if dp > 2.0 else (0, 0, 255), -1, cv2.LINE_AA)
        if state['zoom'] and state['cursor'] is not None:
            cu, cv_ = state['cursor']
            r = 24
            x0, y0 = int(np.clip(cu - r, 0, img.shape[1] - 2 * r)), int(np.clip(cv_ - r, 0, img.shape[0] - 2 * r))
            crop = cv2.resize(big[int(y0 * sc):int((y0 + 2 * r) * sc), int(x0 * sc):int((x0 + 2 * r) * sc)], (288, 288),
                              interpolation=cv2.INTER_NEAREST)
            cv2.drawMarker(crop, (144, 144), (255, 255, 0), cv2.MARKER_CROSS, 16, 1)
            big[8:296, big.shape[1] - 296:big.shape[1] - 8] = crop
        need = max(0, MIN_POINTS.get(state['vis'], 0) - len(state['points']))
        n_out = int((d_pts > 2.0).sum()) if len(d_pts) else 0
        lines = [f"{k + 1}/{len(frames)}  {f['dataset']}  {f['image']}  {f.get('note', '')}",
                 f"visibility {state['vis']}  confidence {state['conf']}  points {len(state['points'])}"
                 + (f"  fit rms {rms:.2f} px" if e is not None else '')
                 + (f"  std c ({std[0]:.1f},{std[1]:.1f}) a {std[2]:.1f} b {std[3]:.1f} px" if (e is not None and np.isfinite(std).all()) else
                    ('  std: not enough points' if e is not None else ''))
                 + (f"   >>> {need} more point(s) needed" if need else '')
                 + (f"   >>> {n_out} ORANGE point(s) > 2 px off the fit: remove if stray" if n_out else ''),
                 "click on the rim (top-face boundary) | right click undo | v visibility | 1/2/3 conf | Enter save+next | b back | s skip | q quit"]
        for i, t in enumerate(lines):
            cv2.putText(big, t, (10, 28 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(big, t, (10, 28 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(WIN, big)
        key = cv2.waitKey(20) & 0xFF
        if key == ord('q') or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord('v'):
            state['vis'] = VIS[(VIS.index(state['vis']) + 1) % 3]
        elif key in CONF:
            state['conf'] = CONF[key]
        elif key == ord('z'):
            state['zoom'] = not state['zoom']
        elif key == ord('c'):
            state['points'] = []
        elif key in (13, 10, ord('n'), ord('s'), ord('b')):
            if key in (13, 10, ord('n')):
                if state['vis'] != 'unidentifiable' and (e is None or need):
                    continue                                       # not enough points for this visibility
                rec = dict(rim_visibility=state['vis'], rim_confidence=state['conf'], annotator=a.annotator,
                           annotated=dt.datetime.now().isoformat(timespec='seconds'), tool='rim_annotator v1',
                           note='manual reference annotation (uncertain), not exact ground truth')
                if state['vis'] != 'unidentifiable':
                    rec.update(rim_ellipse=[float(v) for v in e], rim_points_clicked=[[float(u), float(v)] for u, v in state['points']],
                               rim_fit_rms_px=rms, rim_param_std=[float(v) if np.isfinite(v) else None for v in std],
                               rim_points_outside_2px=n_out)
                labels.setdefault(f['dataset'], {})[f['image']] = rec
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_text(yaml.safe_dump(labels, sort_keys=True))
            k = max(0, k - 1) if key == ord('b') else k + 1
            if k >= len(frames):
                break
            img = load(k)
    cv2.destroyAllWindows()
    n = sum(len(v) for v in labels.values())
    print(f'{n} annotated frames in {out}')


if __name__ == '__main__':
    main()
