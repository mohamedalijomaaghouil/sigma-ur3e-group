"""Lightweight monitor for one benchmark run (ROS 2 sourced). Does NOT subscribe to the image stream
during the measurement (one image only, at start, to check its size against camera_info).

  python3 monitor.py OUT_DIR DURATION_S CAMERA_PID DETECTOR_PID

Writes OUT_DIR/{camera_info_stamps.csv, corners.csv, cpu.csv, camera_info.yaml}.
"""
import sys
import time
from pathlib import Path

import psutil
import rclpy
import yaml
from geometry_msgs.msg import PolygonStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2DArray

out, duration = Path(sys.argv[1]), float(sys.argv[2])
pids = {'camera_node': int(sys.argv[3]), 'detector_node': int(sys.argv[4])}
out.mkdir(parents=True, exist_ok=True)
stamp = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec  # noqa: E731

rclpy.init()
node = Node('benchmark_monitor')
q = QoSProfile(depth=50, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
state = {'info': None, 'img_size': None, 'enc': None, 'run': False}
f_info = open(out / 'camera_info_stamps.csv', 'w')
f_info.write('stamp_s,received_s,width,height\n')
f_corn = open(out / 'corners.csv', 'w')
f_corn.write('stamp_s,received_s,detected,marker_ids,' + ','.join(f'c{k}_{a}' for k in range(4) for a in 'uv') + '\n')
ids = {}


def on_info(m):
    if state['info'] is None:
        state['info'] = m
    if state['run']:
        f_info.write(f'{stamp(m.header):.6f},{time.time():.6f},{m.width},{m.height}\n')


def on_det(m):
    if state['run']:
        ids[round(stamp(m.header), 6)] = ' '.join(d.id for d in m.detections)


def on_corners(m):
    if state['run']:
        pts = [f'{p.x:.4f},{p.y:.4f}' for p in m.polygon.points]
        s = round(stamp(m.header), 6)
        f_corn.write(f'{s:.6f},{time.time():.6f},{int(len(pts) == 4)},{{IDS:{s:.6f}}},'
                     + (','.join(pts) if pts else ',' * 7) + '\n')


def on_image(m):
    state['img_size'], state['enc'] = (m.width, m.height), m.encoding


node.create_subscription(CameraInfo, '/camera/color/camera_info', on_info, q)
node.create_subscription(PolygonStamped, '/perception/aruco/target_corners', on_corners, q)
node.create_subscription(Detection2DArray, '/perception/detections', on_det, q)
img_sub = node.create_subscription(Image, '/camera/color/image_raw', on_image, q)

t_wait = time.time()
while (state['img_size'] is None or state['info'] is None) and time.time() - t_wait < 30:
    rclpy.spin_once(node, timeout_sec=0.1)
node.destroy_subscription(img_sub)
if state['img_size'] is None:
    sys.exit('no image received')

procs = {k: psutil.Process(p) for k, p in pids.items()}
for p in procs.values():
    p.cpu_percent(None)
psutil.cpu_percent(None)
f_cpu = open(out / 'cpu.csv', 'w')
f_cpu.write('t_s,' + ','.join(f'{k}_pct' for k in procs) + ',system_pct\n')
state['run'] = True
t0 = last = time.time()
while time.time() - t0 < duration:
    rclpy.spin_once(node, timeout_sec=0.01)
    if time.time() - last >= 1.0:
        last = time.time()
        vals = [p.cpu_percent(None) for p in procs.values()]
        f_cpu.write(f'{last - t0:.2f},' + ','.join(f'{v:.1f}' for v in vals) + f',{psutil.cpu_percent(None):.1f}\n')
state['run'] = False
for f in (f_info, f_corn, f_cpu):
    f.close()
# fill marker ids into corners.csv
text = (out / 'corners.csv').read_text()
import re  # noqa: E402
text = re.sub(r'\{IDS:([0-9.]+)\}', lambda m: ids.get(round(float(m.group(1)), 6), ''), text)
(out / 'corners.csv').write_text(text)
i = state['info']
(out / 'camera_info.yaml').write_text(yaml.safe_dump({
    'image_size_from_image_msg': list(state['img_size']), 'image_encoding': state['enc'],
    'camera_info_size': [i.width, i.height], 'distortion_model': i.distortion_model,
    'K': [float(x) for x in i.k], 'D': [float(x) for x in i.d], 'P': [float(x) for x in i.p],
    'frame_id': i.header.frame_id, 'cpu_count': psutil.cpu_count()}, sort_keys=False))
print(f'monitor done: {out}', flush=True)
node.destroy_node()
rclpy.shutdown()
