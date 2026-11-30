"""Run the ArUco detector without ROS on still images, a video file or a webcam.

Writes into --out: annotated/ (annotated images), detections.csv (one row per frame),
summary.json (detection rate, latency) and, with --save-video, annotated.mp4.

  python3 -m ur3e_perception.scripts.aruco_offline --images <file|folder> --out <dir>
  python3 -m ur3e_perception.scripts.aruco_offline --video clip.mp4 --out <dir> --save-video
  python3 -m ur3e_perception.scripts.aruco_offline --webcam 0 --show --max-frames 300 --out <dir>
"""
from __future__ import annotations

import argparse
import csv
import json
import platform
from pathlib import Path

import cv2
import numpy as np
import yaml

from ur3e_perception.core.aruco import LABEL, ArucoConfig, ArucoMarkerDetector
from ur3e_perception.core.detection import TargetMonitor, TargetStatus
from ur3e_perception.core.frame_sources import iter_images, iter_video, iter_webcam
from ur3e_perception.core.records import CSV_FIELDS, frame_row
from ur3e_perception.core.visualization import draw_frame


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--images', help='image file or folder')
    src.add_argument('--video', help='video file')
    src.add_argument('--webcam', type=int, help='webcam index (e.g. 0 for /dev/video0)')
    ap.add_argument('--out', required=True, help='output folder (created; must not contain results)')
    ap.add_argument('--config', help='YAML with ArUco parameters (ros__parameters or flat keys)')
    ap.add_argument('--dictionary', help='override, e.g. DICT_4X4_50')
    ap.add_argument('--target-id', type=int, help='override target marker ID')
    ap.add_argument('--refinement', choices=['none', 'subpix', 'contour', 'apriltag'])
    ap.add_argument('--max-frames', type=int)
    ap.add_argument('--show', action='store_true', help='display the annotated frames (q quits)')
    ap.add_argument('--save-video', action='store_true')
    ap.add_argument('--no-annotated', action='store_true', help='do not save annotated images')
    ap.add_argument('--data-kind', choices=['physical', 'synthetic', 'unknown'], default='unknown',
                    help='recorded in summary.json; synthetic and physical results are never mixed')
    return ap.parse_args(argv)


def load_config(args) -> ArucoConfig:
    data = {}
    if args.config:
        raw = yaml.safe_load(Path(args.config).read_text()) or {}
        for value in raw.values():  # ROS parameter file: {node_name: {ros__parameters: {...}}}
            if isinstance(value, dict) and 'ros__parameters' in value:
                raw = value['ros__parameters']
                break
        data = {k: v for k, v in raw.items() if k in ArucoConfig.__dataclass_fields__}
    for key, val in (('dictionary', args.dictionary), ('target_id', args.target_id),
                     ('corner_refinement', args.refinement)):
        if val is not None:
            data[key] = val
    return ArucoConfig.from_dict(data)


def main(argv=None):
    args = parse_args(argv)
    cfg = load_config(args)
    out = Path(args.out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} is not empty; choose a new folder (results are never overwritten)')
    (out / 'annotated').mkdir(parents=True, exist_ok=True)

    if args.images:
        frames, source = iter_images(args.images), args.images
    elif args.video:
        frames, source = iter_video(args.video, args.max_frames), args.video
    else:
        frames, source = iter_webcam(args.webcam, args.max_frames), f'webcam {args.webcam}'

    detector = ArucoMarkerDetector(cfg)
    monitor = TargetMonitor(LABEL, cfg.target_id, cfg.lost_after_frames)
    writer, n, n_det, n_amb, lat = None, 0, 0, 0, []
    with open(out / 'detections.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, CSV_FIELDS)
        w.writeheader()
        for fr in frames:
            frame = detector.detect(fr.image, stamp=fr.stamp, frame_id='camera_color_optical_frame')
            state = monitor.update(frame)
            w.writerow(frame_row(fr.index, fr.source, frame, state, cfg.target_id))
            n += 1
            n_det += state.status is TargetStatus.DETECTED
            n_amb += state.status is TargetStatus.AMBIGUOUS
            lat.append(frame.processing_time_s)
            vis = draw_frame(fr.image, frame, state, cfg.target_id)
            if not args.no_annotated:
                cv2.imwrite(str(out / 'annotated' / f'{fr.index:05d}_{Path(fr.source).stem}.png'), vis)
            if args.save_video:
                if writer is None:
                    writer = cv2.VideoWriter(str(out / 'annotated.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                                             15.0, (vis.shape[1], vis.shape[0]))
                writer.write(vis)
            if args.show:
                cv2.imshow('aruco', vis)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    if writer is not None:
        writer.release()
    if args.show:
        cv2.destroyAllWindows()
    lat_ms = 1e3 * np.asarray(lat) if lat else np.array([np.nan])
    summary = {
        'source': source, 'frames': n, 'target_detected': int(n_det), 'target_ambiguous': int(n_amb),
        'detection_rate': n_det / n if n else None,
        'processing_ms': {'median': float(np.median(lat_ms)), 'p95': float(np.percentile(lat_ms, 95)),
                          'max': float(np.max(lat_ms))},
        'config': cfg.__dict__, 'opencv': cv2.__version__, 'aruco_api': detector.api,
        'machine': platform.machine(), 'python': platform.python_version(),
        'data_kind': args.data_kind,
    }
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
