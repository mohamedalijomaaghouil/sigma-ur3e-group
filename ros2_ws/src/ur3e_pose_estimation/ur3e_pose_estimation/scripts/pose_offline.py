"""Run detection + pose estimation without ROS on a recorded video (e.g. raw.mkv from record_video.py)
or on still images, for one or several PnP methods. The same core code as the node.

  python3 -m ur3e_pose_estimation.scripts.pose_offline --video raw.mkv --frames-csv frames.csv \
      --camera-info camera_info.yaml --marker-side 0.040 --methods ippe_square iterative --out <new dir>

Writes <out>/poses_<method>.csv (records.FIELDS, one row per image), summary.json and, with
--save-video, annotated.mp4 (overlay of the first method). Stamps: from --frames-csv (stream 'raw')
if given, else the video position. The image age check is disabled offline (no live clock).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import cv2

from ur3e_camera.core.camera_info_io import load_camera_info_yaml
from ur3e_perception.core.aruco import LABEL, ArucoConfig, ArucoMarkerDetector
from ur3e_perception.core.detection import TargetMonitor
from ur3e_perception.core.frame_sources import iter_images, iter_video
from ur3e_pose_estimation.core import records
from ur3e_pose_estimation.core.desired import load as load_desired
from ur3e_pose_estimation.core.estimator import MarkerPoseEstimator
from ur3e_pose_estimation.core.intrinsics import camera_for_pnp
from ur3e_pose_estimation.core.marker_model import MarkerModel
from ur3e_pose_estimation.core.validity import PoseCheckConfig
from ur3e_pose_estimation.core.visualization import draw_pose


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--video')
    src.add_argument('--images')
    ap.add_argument('--frames-csv', help="frames.csv from record_video.py (stream 'raw' stamps)")
    ap.add_argument('--camera-info', required=True, help='camera_info YAML (factory or calibrated)')
    ap.add_argument('--frame-id', default='camera_color_optical_frame')
    ap.add_argument('--rectified', action='store_true')
    ap.add_argument('--marker-side', type=float, required=True,
                    help='marker side [m]; 1.0 = translations in marker sides (size not measured)')
    ap.add_argument('--dictionary', default='DICT_4X4_50')
    ap.add_argument('--target-id', type=int, default=0)
    ap.add_argument('--methods', nargs='+', default=['ippe_square'])
    ap.add_argument('--checks', help='YAML with PoseCheckConfig values (flat or under checks:)')
    ap.add_argument('--desired', help='desired pose YAML (overlay only)')
    ap.add_argument('--max-frames', type=int)
    ap.add_argument('--save-video', action='store_true')
    ap.add_argument('--fps', type=float, default=30.0, help='playback rate of annotated.mp4')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)

    out = Path(a.out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} is not empty (results are never overwritten)')
    out.mkdir(parents=True, exist_ok=True)
    import yaml
    checks = {}
    if a.checks:
        raw = yaml.safe_load(Path(a.checks).read_text()) or {}
        for value in list(raw.values()):           # ROS parameter file: {node: {ros__parameters: {...}}}
            if isinstance(value, dict) and 'ros__parameters' in value:
                raw = value['ros__parameters']
        checks = raw.get('checks', raw)
    cfg = PoseCheckConfig.from_dict({k: v for k, v in checks.items() if k in PoseCheckConfig().__dict__})
    cfg = PoseCheckConfig(**{**cfg.__dict__, 'max_image_age_s': float('inf')})
    model = MarkerModel(a.marker_side, a.dictionary, a.target_id)
    cam = camera_for_pnp(load_camera_info_yaml(a.camera_info), a.frame_id, f'file:{a.camera_info}', a.rectified)
    desired = load_desired(a.desired, a.marker_side, a.dictionary, a.target_id) if a.desired else None
    det = ArucoMarkerDetector(ArucoConfig(dictionary=a.dictionary, target_id=a.target_id))
    mon = TargetMonitor(LABEL, a.target_id)
    ests = {m: MarkerPoseEstimator(model, m, cfg) for m in a.methods}
    stamps = None
    if a.frames_csv:
        with open(a.frames_csv) as fh:
            stamps = [float(r['stamp_s']) for r in csv.DictReader(fh) if r['stream'] == 'raw']
    frames = iter_video(a.video, a.max_frames) if a.video else iter_images(a.images)
    files = {m: open(out / f'poses_{m}.csv', 'w', newline='') for m in a.methods}
    writers = {m: csv.DictWriter(f, records.FIELDS) for m, f in files.items()}
    for w in writers.values():
        w.writeheader()
    vw, n = None, 0
    counts = {m: 0 for m in a.methods}
    for fr in frames:
        stamp = stamps[fr.index] if stamps and fr.index < len(stamps) else (fr.stamp if fr.stamp is not None else fr.index / a.fps)
        f = det.detect(fr.image, stamp=stamp, frame_id=a.frame_id)
        st = mon.update(f)
        first = None
        for m, e in ests.items():
            r = e.estimate(st, f.image_size, a.frame_id, cam, None)
            writers[m].writerow(records.row(r, st.detection.keypoints if st.detection else None))
            counts[m] += r.valid
            first = first or r
        if a.save_video:
            vis = draw_pose(fr.image, f, st, first, model, cam.K, cam.D, desired)
            if vw is None:
                vw = cv2.VideoWriter(str(out / 'annotated.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), a.fps,
                                     (vis.shape[1], vis.shape[0]))
            vw.write(vis)
        n += 1
    for f in files.values():
        f.close()
    if vw is not None:
        vw.release()
    summary = {'frames': n, 'valid': counts, 'marker_side_m': a.marker_side, 'methods': a.methods,
               'camera': cam.metadata(), 'checks': cfg.__dict__ | {'max_image_age_s': 'disabled offline'},
               'opencv': cv2.__version__, 'source': a.video or a.images}
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, default=float))
    print(json.dumps({'frames': n, 'valid': counts}, indent=1))


if __name__ == '__main__':
    main()
