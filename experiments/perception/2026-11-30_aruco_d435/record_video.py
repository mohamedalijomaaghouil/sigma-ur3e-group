"""Record the D435 ArUco session as video (run with the ROS 2 environment sourced).

Writes into OUT (default data/perception/2026-11-30_aruco_d435_video/, not in git: it can show people):
  raw.mkv        /camera/color/image_raw, LOSSLESS (FFV1), for re-running detection offline
  annotated.mp4  /perception/aruco/debug_image (overlay), for reports and presentations
  frames.csv     stream, frame index in its video, header stamp, receive time -> link to the rosbag

  python3 record_video.py [OUT] [--fps FPS]   # stop with Ctrl+C (SIGINT) so the files are closed properly
FPS is only the playback rate written in the video files (default 30, the profile of this session);
the true timing of every frame is in frames.csv.
"""
import argparse
import csv
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

_ap = argparse.ArgumentParser()
_ap.add_argument('out', nargs='?', default=str(Path(__file__).resolve().parents[3]
                                               / 'data/perception/2026-11-30_aruco_d435_video'))
_ap.add_argument('--fps', type=float, default=30.0)
_ap.add_argument('--annotated-topic', default='/perception/aruco/debug_image')
_args, _ = _ap.parse_known_args()
OUT = Path(_args.out)
FPS = _args.fps
ANNOTATED_TOPIC = _args.annotated_topic


class Recorder(Node):
    def __init__(self):
        super().__init__('session_video_recorder')
        if OUT.exists() and any(OUT.iterdir()):
            raise SystemExit(f'{OUT} is not empty (results are never overwritten)')
        OUT.mkdir(parents=True, exist_ok=True)
        self.br = CvBridge()
        self.writers, self.counts = {}, {'raw': 0, 'annotated': 0}
        self.csv_file = open(OUT / 'frames.csv', 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['stream', 'index', 'stamp_s', 'received_s'])
        q = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/camera/color/image_raw', lambda m: self.write('raw', m), q)
        self.create_subscription(Image, ANNOTATED_TOPIC, lambda m: self.write('annotated', m), q)
        self.get_logger().info(f'recording into {OUT}')

    def write(self, stream, msg):
        img = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if stream not in self.writers:
            name, fourcc = ('raw.mkv', 'FFV1') if stream == 'raw' else ('annotated.mp4', 'mp4v')
            self.writers[stream] = cv2.VideoWriter(str(OUT / name), cv2.VideoWriter_fourcc(*fourcc), FPS,
                                                   (img.shape[1], img.shape[0]))
        self.writers[stream].write(img)
        self.csv.writerow([stream, self.counts[stream], f'{msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec:.6f}',
                           f'{time.time():.6f}'])
        self.counts[stream] += 1

    def close(self):
        for w in self.writers.values():
            w.release()
        self.csv_file.close()
        print(f'closed: {self.counts}', flush=True)


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
