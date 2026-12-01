"""Live cap-detection viewer: D435 colour image -> C0 hybrid detector (core/hybrid_cap.py) -> annotated window.

Shows every HSV candidate (green = selected cap, red = rejected, with geometric score and evidence), the verified
rim (cyan) when rim_valid, and a status bar: cap / rim validity, reason, rim source, latency, frame rate.
Detection only: no pose, no robot. Parameters: image_topic, params_file (HSV profile), variant (C0a | C0b).
Keys: v = switch C0a / C0b   f = freeze   p = snapshot (raw + annotated PNG to out_dir)   q / Esc = quit
"""
from __future__ import annotations

import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from ur3e_perception.core.cap_eval import METHODS

WIN = 'cap detection (C0)'


class Receiver(Node):
    def __init__(self):
        super().__init__('cap_viewer')
        share = Path(get_package_share_directory('ur3e_perception'))
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('params_file', str(share / 'config' / 'cap_profiles' / 'dark_blue_cap.yaml'))
        self.declare_parameter('variant', 'C0b')
        self.declare_parameter('out_dir', str(Path.home() / 'sigma-ur3e-group' / 'data' / 'perception' / 'cap_viewer'))
        self.lock, self.msg, self.stamps = threading.Lock(), None, deque(maxlen=30)
        q = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, q)

    def on_image(self, m):
        with self.lock:
            self.msg = m
            self.stamps.append(time.monotonic())

    def rate_hz(self):
        with self.lock:
            s = list(self.stamps)
        return (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else 0.0


def status_bar(width, out, variant, ms, hz, frozen):
    m = out.metrics
    cap = m.get('reject_reason') == 'accepted'
    rim = cap and m.get('rim_reason') == 'valid'
    bar = np.full((48, width, 3), 30, np.uint8)
    for i, (lab, ok) in enumerate((('CAP', cap), ('RIM', rim))):
        x = 8 + i * 110
        cv2.rectangle(bar, (x, 8), (x + 100, 40), (0, 160, 0) if ok else (0, 0, 170), -1)
        cv2.putText(bar, f"{lab} {'valid' if ok else 'invalid'}", (x + 6, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    info = (f"{variant}  {m.get('evidence', '') if cap else m.get('reject_reason', '')}"
            f"{'  rim: ' + (m.get('rim_source') or m.get('rim_reason', '')) if cap else ''}"
            f"  |  {ms:.0f} ms  {hz:.0f} Hz{'  FROZEN' if frozen else ''}")
    cv2.putText(bar, info, (236, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
    return bar


def run(node: Receiver):
    bridge, variant = CvBridge(), node.get_parameter('variant').value
    params = node.get_parameter('params_file').value
    out_dir = Path(node.get_parameter('out_dir').value)
    frozen, img, last = False, None, None
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    while rclpy.ok():
        if not frozen:
            with node.lock:
                m = node.msg
            if m is not None and m is not last:
                last, img = m, bridge.imgmsg_to_cv2(m, 'bgr8')
        if img is None:
            blank = np.full((480, 640, 3), 40, np.uint8)
            cv2.putText(blank, 'waiting for /camera/color/image_raw ...', (120, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            cv2.imshow(WIN, blank)
        else:
            t = time.perf_counter()
            out = METHODS[variant](img, params)
            ms = 1e3 * (time.perf_counter() - t)
            cv2.imshow(WIN, np.vstack([out.overlay, status_bar(out.overlay.shape[1], out, variant, ms, node.rate_hz(), frozen)]))
        k = cv2.waitKey(1) & 0xFF
        if k in (ord('q'), 27):
            break
        if k == ord('v'):
            variant = 'C0a' if variant == 'C0b' else 'C0b'
        elif k == ord('f'):
            frozen = not frozen
        elif k == ord('p') and img is not None:
            out_dir.mkdir(parents=True, exist_ok=True)
            stem = time.strftime('%Y%m%d_%H%M%S')
            cv2.imwrite(str(out_dir / f'{stem}_raw.png'), img)
            cv2.imwrite(str(out_dir / f'{stem}_{variant}.png'), out.overlay)
            node.get_logger().info(f'snapshot {stem} -> {out_dir}')
    cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = Receiver()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        run(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ex.shutdown(timeout_sec=1.0)
        th.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        th.join(timeout=1.0)


if __name__ == '__main__':
    main()
