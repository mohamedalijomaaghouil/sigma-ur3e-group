"""ROS 2 wrapper of the ArUco detector. All algorithms live in `ur3e_perception.core`.

Subscribes
  image_topic (default /camera/color/image_raw)          sensor_msgs/Image (raw, not rectified)
Publishes (every output carries the header of the image it was computed from)
  /perception/detections        vision_msgs/Detection2DArray  all markers of the dictionary (D5);
                                                               empty array = nothing detected
  /perception/aruco/target_corners  geometry_msgs/PolygonStamped  the 4 ordered corners of the
                                    target [px, raw image]; EMPTY polygon when the target is not
                                    detected or ambiguous (never a previous detection)
  /perception/aruco/debug_image  sensor_msgs/Image (bgr8)     overlay, if publish_debug_image

Benchmarking (off by default): timing_log_path:=<file.csv> writes one row per image with the image
stamp, the age of the image when the callback starts, the detection time and the age when the outputs
are published. The node is resolution- and rate-agnostic: the camera profile is set at the camera.

Calibration is not used: detection works on raw pixels. Pose estimation (Group B) will subscribe
to the corners together with the paired camera_info.
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point32, PolygonStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from ur3e_perception.core.aruco import LABEL, ArucoConfig, ArucoMarkerDetector
from ur3e_perception.core.detection import TargetMonitor, TargetStatus
from ur3e_perception.core.visualization import draw_frame


def image_qos(reliability: str, depth: int) -> QoSProfile:
    # Same default as ur3e_camera (reliable, measured on 26/11/2026; decision still to confirm).
    if reliability not in ('reliable', 'best_effort'):
        raise ValueError("reliability must be 'reliable' or 'best_effort'")
    return QoSProfile(depth=depth, history=HistoryPolicy.KEEP_LAST,
                      reliability=(ReliabilityPolicy.RELIABLE if reliability == 'reliable'
                                   else ReliabilityPolicy.BEST_EFFORT))


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        defaults = ArucoConfig()
        p = {
            'image_topic': '/camera/color/image_raw',
            'reliability': 'reliable',
            'qos_depth': 1,                 # keep only the newest image: never queue stale frames
            'publish_debug_image': True,
            'dictionary': defaults.dictionary,
            'target_id': defaults.target_id,
            'corner_refinement': defaults.corner_refinement,
            'refinement_win_size': defaults.refinement_win_size,
            'refinement_max_iterations': defaults.refinement_max_iterations,
            'refinement_min_accuracy': defaults.refinement_min_accuracy,
            'min_marker_perimeter_rate': defaults.min_marker_perimeter_rate,
            'lost_after_frames': defaults.lost_after_frames,
            'edge_support': defaults.edge_support,
            'stats_period_s': 5.0,
            'timing_log_path': '',          # '' = off; CSV with per-frame timing (benchmarks only)
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.cfg = ArucoConfig.from_dict({k: g(k) for k in ArucoConfig.__dataclass_fields__})
        self.detector = ArucoMarkerDetector(self.cfg)
        self.monitor = TargetMonitor(LABEL, self.cfg.target_id, self.cfg.lost_after_frames)
        self.bridge = CvBridge()
        self.debug = bool(g('publish_debug_image'))

        self.pub_det = self.create_publisher(Detection2DArray, '/perception/detections', 10)
        self.pub_corners = self.create_publisher(PolygonStamped, '/perception/aruco/target_corners', 10)
        self.pub_debug = (self.create_publisher(Image, '/perception/aruco/debug_image', 2)
                          if self.debug else None)
        self.create_subscription(Image, g('image_topic'), self.on_image,
                                 image_qos(g('reliability'), int(g('qos_depth'))))
        self._lat, self._age, self._n, self._n_det = [], [], 0, 0
        self._timing = None
        if g('timing_log_path'):
            self._timing = open(g('timing_log_path'), 'w', buffering=1 << 16)
            self._timing.write('stamp_s,age_at_callback_ms,convert_ms,detect_ms,age_at_publish_ms,n_markers,detected\n')
        self.create_timer(float(g('stats_period_s')), self.report)
        self.get_logger().info(
            f'ArUco {self.cfg.dictionary} target id {self.cfg.target_id}, refinement '
            f'{self.cfg.corner_refinement}, OpenCV API {self.detector.api}; listening on {g("image_topic")}')

    def on_image(self, msg: Image):
        t_cb = self.get_clock().now().nanoseconds * 1e-9
        p0 = time.perf_counter()
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        convert_s = time.perf_counter() - p0
        frame = self.detector.detect(img, stamp=stamp, frame_id=msg.header.frame_id)
        try:
            state = self.monitor.update(frame)
        except ValueError:  # image older than the previous one (e.g. bag restarted)
            self.get_logger().warn('image stamp went backwards: target monitor reset')
            self.monitor = TargetMonitor(LABEL, self.cfg.target_id, self.cfg.lost_after_frames)
            state = self.monitor.update(frame)

        arr = Detection2DArray(header=msg.header)
        for d in frame.detections:
            det = Detection2D(header=msg.header, id=str(d.instance_id))
            u0, v0, u1, v1 = d.bbox
            det.bbox.center.position.x = float(0.5 * (u0 + u1))
            det.bbox.center.position.y = float(0.5 * (v0 + v1))
            det.bbox.size_x, det.bbox.size_y = float(u1 - u0), float(v1 - v0)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = LABEL
            hyp.hypothesis.score = float(d.score) if d.score is not None else 1.0  # edge support (1.0 if off)
            det.results.append(hyp)
            arr.detections.append(det)
        self.pub_det.publish(arr)

        poly = PolygonStamped(header=msg.header)
        if state.detection is not None:
            poly.polygon.points = [Point32(x=float(u), y=float(v), z=0.0) for u, v in state.detection.keypoints]
        self.pub_corners.publish(poly)

        if self.pub_debug is not None and self.pub_debug.get_subscription_count() > 0:
            vis = draw_frame(img, frame, state, self.cfg.target_id)
            out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            out.header = msg.header
            self.pub_debug.publish(out)

        now = self.get_clock().now().nanoseconds * 1e-9
        if self._timing is not None:
            self._timing.write(f'{stamp:.6f},{1e3 * (t_cb - stamp):.3f},{1e3 * convert_s:.3f},'
                               f'{1e3 * frame.processing_time_s:.3f},{1e3 * (now - stamp):.3f},'
                               f'{len(frame.detections)},{int(state.detection is not None)}\n')
        self._lat.append(frame.processing_time_s)
        self._age.append(now - stamp)
        self._n += 1
        self._n_det += state.status is TargetStatus.DETECTED
        if state.recovered:
            self.get_logger().info('target recovered')
        elif state.lost and state.consecutive_misses == self.cfg.lost_after_frames:
            self.get_logger().warn(f'target lost ({state.status.value})')

    def report(self):
        if not self._n:
            self.get_logger().info('no image received yet', throttle_duration_sec=10.0)
            return
        lat = 1e3 * np.asarray(self._lat)
        age = 1e3 * np.asarray(self._age)
        self.get_logger().info(
            f'{self._n} images, target in {self._n_det} | processing median {np.median(lat):.1f} ms, '
            f'p95 {np.percentile(lat, 95):.1f} ms | image age at output median {np.median(age):.1f} ms')
        self._lat, self._age, self._n, self._n_det = [], [], 0, 0


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node._timing is not None:
            node._timing.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
