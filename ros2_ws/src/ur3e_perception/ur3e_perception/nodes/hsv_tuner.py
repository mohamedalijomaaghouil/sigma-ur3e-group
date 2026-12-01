"""Interactive HSV tuning tool for bottle-cap detection, method A (core: ur3e_perception/core/hsv_cap.py).

Live D435 image (/camera/color/image_raw) -> HSV mask -> morphology -> contours -> region recovery (variant A0/A1/A2)
-> candidates, all shown live:
  left: image with accepted (green: bbox, score, region centroid) and rejected (red: reason) candidates
  right: colour mask (white) + pixels added by recovery (magenta);  bottom: cursor pixel BGR/HSV, samples, variant,
  recovered share, processing time, frame rate
Controls window: trackbars for the primary HSV interval, blur, morphology, variant (0 = A0 none, 1 = A1 hull,
2 = A2 highlight), highlight thresholds, recovery guard and candidate filters. Extra HSV intervals and the profile name
come from the loaded YAML (params_file, e.g. config/cap_profiles/<profile>.yaml) and are kept when saving.

Mouse (on the image): move = inspect the pixel; left click = add a 5x5 HSV sample; right click = clear samples.
Keys: a = set H/S/V from the samples (5-95th percentile + margin, a starting point only)
Autosave: the current parameters go to <out_dir>/hsv_params_autosave.yaml every 5 s and on exit, and are loaded
automatically at the next start (unless params_file is given), so a session is never lost.
      s = save parameters to YAML     p = snapshot (raw, annotated, mask PNG)
      r = start/stop recording raw + annotated images (dataset format D2, ur3e_camera DatasetWriter)
      f = freeze/unfreeze the frame   q / Esc = quit
Never commands the robot. The ArUco pipeline is not used or modified.
"""
from __future__ import annotations

import datetime as dt
import subprocess
import threading
import time
from collections import deque
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from ur3e_camera.core.dataset import DatasetManifest, DatasetWriter
from ur3e_camera.nodes.ros_conversions import intrinsics_from_msg
from ur3e_perception.core.hsv_cap import (RECOVERY_MODES, VARIANT_NAME, HsvCapParams, detect_caps, load_params,
                                          save_params, suggest_range)

WIN, CTRL = 'Cap HSV tuner (q quit, s save, r record, p snapshot, a auto, f freeze)', 'Cap HSV controls'
REPO = Path(__file__).resolve().parents[5] if (Path(__file__).resolve().parents[5] / '.git').exists() else Path.cwd()
TODAY = dt.date.today().isoformat()

# trackbar name -> (param field, max, scale): value = trackbar / scale
BARS = [('H min', 'h_min', 179, 1), ('H max', 'h_max', 179, 1), ('S min', 's_min', 255, 1), ('S max', 's_max', 255, 1),
        ('V min', 'v_min', 255, 1), ('V max', 'v_max', 255, 1), ('Blur k', 'blur_ksize', 15, 1),
        ('Open k', 'open_ksize', 21, 1), ('Open it', 'open_iter', 5, 1), ('Close k', 'close_ksize', 31, 1),
        ('Close it', 'close_iter', 5, 1), ('Variant 0/1/2', 'recovery', 2, 1), ('HL V min', 'hl_v_min', 255, 1),
        ('HL S max', 'hl_s_max', 255, 1), ('Max recov %', 'max_recovered_frac', 100, 100),
        ('Min area', 'min_area_px', 20000, 1), ('Max area/100', 'max_area_px', 3000, 0.01),
        ('Min solid %', 'min_solidity', 100, 100), ('Min extent %', 'min_extent', 100, 100),
        ('Max aspect x10', 'max_aspect', 60, 10), ('Min score %', 'min_score', 100, 100)]


def _git_commit() -> str:
    try:
        return subprocess.run(['git', '-C', str(REPO), 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return ''


class Receiver(Node):
    def __init__(self):
        super().__init__('hsv_tuner')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('params_file', '')
        self.declare_parameter('out_dir', str(REPO / 'experiments' / 'perception' / f'{TODAY}_cap_hsv_tuning'))
        self.declare_parameter('record_dir', str(REPO / 'data' / 'perception' / f'{TODAY}_cap_hsv'))
        self.declare_parameter('record_hz', 5.0)
        self.lock, self.msg, self.info, self.stamps = threading.Lock(), None, None, deque(maxlen=120)
        q = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, q)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value, self.on_info, q)

    def on_image(self, m):
        with self.lock:
            self.msg = m
            self.stamps.append(time.monotonic())

    def on_info(self, m):
        self.info = m

    def rate_hz(self):
        with self.lock:
            s = list(self.stamps)
        return (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else 0.0


class Tuner:
    def __init__(self, node: Receiver):
        self.node, self.bridge = node, CvBridge()
        pf = node.get_parameter('params_file').value
        self.out_dir = Path(node.get_parameter('out_dir').value)
        self.autosave_file = self.out_dir / 'hsv_params_autosave.yaml'
        if not pf and self.autosave_file.is_file():
            pf = str(self.autosave_file)                               # continue the last session
        self.params = load_params(pf) if pf else HsvCapParams()        # full range: nothing hard-coded
        self.params_source = pf or 'defaults (full range)'
        self.autosave_t = time.monotonic()
        self.rec_root = Path(node.get_parameter('record_dir').value)
        self.rec_period = 1.0 / max(0.1, float(node.get_parameter('record_hz').value))
        self.samples, self.cursor, self.frozen, self.frame = [], None, False, None
        self.proc_ms = deque(maxlen=60)
        self.rec, self.rec_t, self.msg_log = None, 0.0, 'ready'
        cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow(CTRL, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(CTRL, 560, 760)
        for name, field, mx, scale in BARS:
            v = getattr(self.params, field)
            v = RECOVERY_MODES.index(v) if field == 'recovery' else v
            cv2.createTrackbar(name, CTRL, int(round(v * scale)), mx, lambda v: None)
        cv2.setMouseCallback(WIN, self.on_mouse)

    # ---------------------------------------------------------------- parameters
    def read_bars(self) -> HsvCapParams:
        vals = {'profile': self.params.profile, 'extra_intervals': self.params.extra_intervals}
        for name, field, _, scale in BARS:
            v = cv2.getTrackbarPos(name, CTRL) / scale
            if field == 'recovery':
                vals[field] = RECOVERY_MODES[int(round(v))]
            else:
                vals[field] = int(round(v)) if isinstance(getattr(self.params, field), int) else float(v)
        vals['max_area_px'] = max(int(vals['max_area_px']), vals['min_area_px'])
        vals['s_max'], vals['v_max'] = max(vals['s_max'], vals['s_min']), max(vals['v_max'], vals['v_min'])
        vals['max_aspect'] = max(1.0, vals['max_aspect'])
        self.params = HsvCapParams(**vals).validate()
        return self.params

    def set_bars(self, d: dict):
        for name, field, _, scale in BARS:
            if field in d and field != 'recovery':
                cv2.setTrackbarPos(name, CTRL, int(round(d[field] * scale)))

    # ---------------------------------------------------------------- mouse
    def on_mouse(self, event, x, y, flags, _):
        if self.frame is None or not (0 <= x < self.frame.shape[1] and 0 <= y < self.frame.shape[0]):
            self.cursor = None
            return
        self.cursor = (x, y)
        if event == cv2.EVENT_LBUTTONDOWN:
            hsv = cv2.cvtColor(self.frame, cv2.COLOR_BGR2HSV)
            patch = hsv[max(0, y - 2):y + 3, max(0, x - 2):x + 3].reshape(-1, 3)
            self.samples.extend(patch.tolist())
            self.msg_log = f'sample at ({x},{y}): {len(self.samples)} px'
        elif event == cv2.EVENT_RBUTTONDOWN:
            self.samples = []
            self.msg_log = 'samples cleared'

    # ---------------------------------------------------------------- drawing
    def annotate(self, img, cands):
        out = img.copy()
        for k in cands[::-1]:
            col = (0, 220, 0) if k.accepted else (0, 0, 255)
            cv2.drawContours(out, [k.contour.reshape(-1, 1, 2)], -1, col, 2 if k.accepted else 1)
            x0, y0, x1, y1 = k.bbox.astype(int)
            if k.accepted:
                cv2.rectangle(out, (x0, y0), (x1, y1), col, 1)
                u, v = k.centroid.astype(int)
                cv2.drawMarker(out, (u, v), (255, 255, 0), cv2.MARKER_CROSS, 14, 2)
            txt = f'{k.score:.2f}' + ('' if k.accepted else f' {k.reject_reason}')
            cv2.putText(out, txt, (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        return out

    def info_bar(self, width, frame, cands, ms):
        bar = np.full((96, width, 3), 30, np.uint8)
        acc = [k for k in cands if k.accepted]
        best = (f'best score {acc[0].score:.2f} area {acc[0].area_px:.0f} px recovered {100 * acc[0].recovered_frac:.0f}% '
                f'centroid ({acc[0].centroid[0]:.0f},{acc[0].centroid[1]:.0f}) [region, not rim]') if acc else 'no accepted candidate'
        cur = ''
        if self.cursor is not None and self.frame is not None:
            x, y = self.cursor
            b, g, r = self.frame[y, x]
            h, s, v = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0]
            cur = f'pixel ({x},{y})  BGR {b},{g},{r}  HSV {h},{s},{v}'
        p = self.params
        lines = [f'{cur}    samples {len(self.samples)}    {"FROZEN" if self.frozen else "live"}    '
                 f'profile {p.profile}  variant {VARIANT_NAME[p.recovery]} ({p.recovery})    '
                 f'{"REC " + str(self.rec[0].count) if self.rec else ""}',
                 f'H {p.h_min}-{p.h_max} S {p.s_min}-{p.s_max} V {p.v_min}-{p.v_max}  open {p.open_ksize}x{p.open_iter} '
                 f'close {p.close_ksize}x{p.close_iter}   accepted {len(acc)} / candidates {len(cands)}   {best}',
                 f'processing {ms:.1f} ms (median {np.median(self.proc_ms) if self.proc_ms else 0:.1f})   '
                 f'camera {self.node.rate_hz():.1f} Hz   {self.msg_log}   [start: {Path(self.params_source).name}]']
        for i, t in enumerate(lines):
            cv2.putText(bar, t, (8, 26 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
        return bar

    # ---------------------------------------------------------------- saving
    def save_yaml(self):
        meta = dict(saved=dt.datetime.now().isoformat(timespec='seconds'), git_commit=_git_commit(),
                    tuned_on='D435 RGB live', started_from=self.params_source, hsv_samples=len(self.samples),
                    note='method A thresholds; tuned interactively with hsv_tuner')
        stamp = dt.datetime.now().strftime('%H%M%S')
        f = save_params(self.params, self.out_dir / f'hsv_params_{stamp}.yaml', meta)
        save_params(self.params, self.out_dir / 'hsv_params_latest.yaml', meta)
        self.msg_log = f'saved {f.name}'

    def autosave(self, force=False):
        if force or time.monotonic() - self.autosave_t > 5.0:
            save_params(self.params, self.autosave_file, dict(autosave=dt.datetime.now().isoformat(timespec='seconds'),
                                                              started_from=self.params_source))
            self.autosave_t = time.monotonic()

    def snapshot(self, raw, ann, mask):
        d = self.out_dir / 'snapshots'
        d.mkdir(parents=True, exist_ok=True)
        stamp = dt.datetime.now().strftime('%H%M%S_%f')[:-3]
        for name, img in (('raw', raw), ('annotated', ann), ('mask', mask)):
            cv2.imwrite(str(d / f'{stamp}_{name}.png'), img)
        save_params(self.params, d / f'{stamp}_params.yaml')
        self.msg_log = f'snapshot {stamp}'

    def toggle_record(self):
        if self.rec:
            for w in self.rec:
                w.close()
            self.msg_log = f'recording stopped: {self.rec[0].count} frames in {self.rec[0].dir.parent}'
            self.rec = None
            return
        name = dt.datetime.now().strftime('%H%M%S')
        cols = ['n_accepted', 'best_score', 'center_u', 'center_v', 'area_px', 'processing_ms',
                'h_min', 'h_max', 's_min', 's_max', 'v_min', 'v_max']
        writers = []
        for kind in ('raw', 'annotated'):
            m = DatasetManifest(name=f'{name}_{kind}', purpose=f'cap HSV method A, {kind} images', camera_model='D435',
                                profile='640x480@60', git_commit=_git_commit(), notes='hsv_tuner recording')
            writers.append(DatasetWriter(self.rec_root, m, extra_columns=cols))
        save_params(self.params, self.rec_root / f'{name}_params.yaml')
        self.rec, self.rec_t = writers, 0.0
        self.msg_log = f'recording to {self.rec_root}/{name}_*'

    def record(self, raw, ann, msg, frame, ms):
        now = time.monotonic()
        if now - self.rec_t < self.rec_period:
            return
        self.rec_t = now
        d = frame.detections[0] if frame.detections else None
        p = self.params
        extra = dict(n_accepted=len(frame.detections), best_score=f'{d.score:.3f}' if d else '',
                     center_u=f'{d.center[0]:.2f}' if d else '', center_v=f'{d.center[1]:.2f}' if d else '',
                     area_px=f'{d.area_px:.0f}' if d else '', processing_ms=f'{ms:.2f}', h_min=p.h_min, h_max=p.h_max,
                     s_min=p.s_min, s_max=p.s_max, v_min=p.v_min, v_max=p.v_max)
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.node.info is not None:
            for w in self.rec:
                w.set_camera_info(intrinsics_from_msg(self.node.info))
        self.rec[0].add_frame(raw, stamp, msg.header.frame_id, extra=extra)
        self.rec[1].add_frame(ann, stamp, msg.header.frame_id, extra=extra)

    # ---------------------------------------------------------------- loop
    def run(self):
        last_msg = None
        while rclpy.ok():
            with self.node.lock:
                msg = self.node.msg
            if msg is not None and (not self.frozen or self.frame is None) and msg is not last_msg:
                self.frame, last_msg = self.bridge.imgmsg_to_cv2(msg, 'bgr8'), msg
            if self.frame is None:
                if cv2.waitKey(30) & 0xFF in (ord('q'), 27):
                    break
                continue
            p = self.read_bars()
            self.autosave()
            res = detect_caps(self.frame, p, frame_id=msg.header.frame_id if msg else '')
            frame, mask, cands = res.frame, res.colour_mask, res.candidates
            ms = 1e3 * frame.processing_time_s
            self.proc_ms.append(ms)
            ann = self.annotate(self.frame, cands)
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            mask_bgr[res.recovered_mask > 0] = (255, 0, 255)          # recovered by A1/A2: magenta
            for k in cands:
                if k.accepted:
                    cv2.drawContours(mask_bgr, [k.contour.reshape(-1, 1, 2)], -1, (0, 220, 0), 2)
            top = np.hstack([ann, mask_bgr])
            cv2.imshow(WIN, np.vstack([top, self.info_bar(top.shape[1], frame, cands, ms)]))
            if self.rec and not self.frozen:
                self.record(self.frame, ann, last_msg, frame, ms)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                break
            if k == ord('s'):
                self.save_yaml()
            elif k == ord('p'):
                self.snapshot(self.frame, ann, mask_bgr)
            elif k == ord('r'):
                self.toggle_record()
            elif k == ord('f'):
                self.frozen = not self.frozen
                self.msg_log = 'frozen' if self.frozen else 'live'
            elif k == ord('a'):
                if self.samples:
                    r = suggest_range(np.array(self.samples))
                    self.set_bars(r)
                    self.msg_log = f'auto from {len(self.samples)} samples: ' + ' '.join(f'{a}={b}' for a, b in r.items())
                else:
                    self.msg_log = 'no samples: left-click on the cap first'
        if self.rec:
            self.toggle_record()
        self.autosave(force=True)
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = Receiver()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)          # ROS in its own thread: the GUI never starves it
    th.start()
    try:
        Tuner(node).run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ex.shutdown(timeout_sec=1.0)
        th.join(timeout=2.0)                                    # let the ROS thread leave C++ before teardown
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=1.0)


if __name__ == '__main__':
    main()
