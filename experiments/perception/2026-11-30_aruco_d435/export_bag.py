"""Export the D435 session rosbag to detections.csv (one row per image). Needs ROS 2 sourced.
  python3 export_bag.py [BAG]   (default: data/perception/2026-11-30_aruco_d435_bag)
"""
import csv
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAG = Path(sys.argv[1] if len(sys.argv) > 1 else HERE.parents[2] / 'data/perception/2026-11-30_aruco_d435_bag')

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
rows, info = {}, None
while reader.has_next():
    topic, data, t_rec = reader.read_next()
    msg = deserialize_message(data, types[topic])
    if topic == '/camera/color/camera_info':
        info = info or msg
        continue
    stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
    r = rows.setdefault(stamp, {'stamp_s': f'{stamp:.6f}'})
    if topic == '/perception/aruco/target_corners':
        r['received_s'] = f'{t_rec * 1e-9:.6f}'
        r['detected'] = int(len(msg.polygon.points) == 4)
        for k, p in enumerate(msg.polygon.points):
            r[f'c{k}_u'], r[f'c{k}_v'] = f'{p.x:.4f}', f'{p.y:.4f}'
    elif topic == '/perception/detections':
        r['marker_ids'] = ' '.join(d.id for d in msg.detections)
fields = ['stamp_s', 'received_s', 'detected', 'marker_ids'] + [f'c{k}_{a}' for k in range(4) for a in 'uv']
with open(HERE / 'detections.csv', 'w', newline='') as fh:
    w = csv.DictWriter(fh, fields, restval='')
    w.writeheader()
    for s in sorted(rows):
        w.writerow(rows[s])
(HERE / 'camera_info_factory.yaml').write_text(
    f'# D435 colour camera_info as published by the driver (FACTORY values, not our calibration)\n'
    f'width: {info.width}\nheight: {info.height}\ndistortion_model: {info.distortion_model}\n'
    f'K: {list(info.k)}\nD: {list(info.d)}\nframe_id: {info.header.frame_id}\n')
print(f'{len(rows)} frames exported')
