"""ArUco marker pose estimation node (Group B, PBVS perception). Algorithms: ur3e_perception.core
(detection, edge support) and ur3e_pose_estimation.core (PnP, validity, desired pose, filters).

Subscribes
  image_topic        sensor_msgs/Image (raw unless image_is_rectified)
  camera_info_topic  sensor_msgs/CameraInfo (when intrinsics_source = camera_info_topic)
Publishes (header = the image header; nothing is ever republished from an older image)
  /perception/aruco/marker_pose          geometry_msgs/PoseStamped  T_cam_marker, VALID poses only (raw)
  /perception/aruco/marker_pose_filtered geometry_msgs/PoseStamped  same after the temporal filter (if filter != none)
  /perception/aruco/marker_pose_desired  geometry_msgs/PoseStamped  T_camdes_marker, frame_id 'camera_desired' (latched)
  /perception/aruco/pose_status          diagnostic_msgs/DiagnosticArray  every image: valid, reasons, errors, timing
  /perception/aruco/pose_debug_image     sensor_msgs/Image  overlay (only computed when subscribed)
  TF (publish_tf): <camera frame> -> aruco_marker (valid poses), aruco_marker -> camera_desired (static)
Services
  ~/teach_desired_pose  std_srvs/Trigger  start collecting teach_samples valid, stable poses; the result
                        is saved under desired_save_dir and becomes the active desired pose
"""
from __future__ import annotations

import csv
import datetime as dt
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ur3e_camera.core.camera_info_io import CameraIntrinsics, load_camera_info_yaml
from ur3e_geometry.transforms import matrix_to_quat
from ur3e_perception.core.aruco import LABEL, ArucoConfig, ArucoMarkerDetector
from ur3e_perception.core.detection import TargetMonitor
from ur3e_pose_estimation.core import desired as DP
from ur3e_pose_estimation.core import records
from ur3e_pose_estimation.core.estimator import MarkerPoseEstimator, PoseResult
from ur3e_pose_estimation.core.filters import make_filter
from ur3e_pose_estimation.core.intrinsics import CalibrationError, camera_for_pnp
from ur3e_pose_estimation.core.marker_model import MarkerModel
from ur3e_pose_estimation.core.validity import PoseCheckConfig
from ur3e_pose_estimation.core.visualization import draw_pose


def _pose_msg(header, T, frame_id=None):
    m = PoseStamped()
    m.header = header
    if frame_id:
        m.header.frame_id = frame_id
    t, q = T[:3, 3], matrix_to_quat(T[:3, :3])
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, t)
    m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, q)
    return m


def _tf_msg(stamp, parent, child, T):
    m = TransformStamped()
    m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
    t, q = T[:3, 3], matrix_to_quat(T[:3, :3])
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, t)
    m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = map(float, q)
    return m


class ArucoPoseEstimatorNode(Node):
    def __init__(self):
        super().__init__('aruco_pose_estimator')
        a = ArucoConfig()
        params = {
            'image_topic': '/camera/color/image_raw', 'camera_info_topic': '/camera/color/camera_info',
            'intrinsics_source': 'camera_info_topic',      # camera_info_topic | file
            'camera_info_file': '', 'expected_frame_id': '', 'image_is_rectified': False,
            'reliability': 'reliable', 'qos_depth': 1,
            'marker_side_m': 0.0,                         # MUST be measured and set; 0 = not set -> no pose
            'dictionary': a.dictionary, 'target_id': a.target_id, 'corner_refinement': a.corner_refinement,
            'edge_support': True, 'lost_after_frames': 1,
            'method': 'ippe_square_lm', 'compare_method': '',  # ippe_square_lm | ippe_square | iterative
            'filter': 'none', 'filter_alpha': 0.3, 'filter_window': 5, 'filter_min_cutoff_hz': 1.0,
            'filter_beta_t': 50.0, 'filter_beta_r': 5.0,
            'desired_pose_file': '', 'desired_save_dir': str(Path.home() / '.ros' / 'ur3e_desired_poses'),
            'teach_samples': 60, 'teach_max_translation_std_m': 0.002, 'teach_max_rotation_rms_deg': 2.0,
            'teach_max_translation_drift_m': 0.001, 'teach_max_rotation_drift_deg': 0.5,
            'publish_debug_image': True, 'publish_tf': True, 'marker_frame': 'aruco_marker',
            'desired_frame': 'camera_desired', 'log_path': '', 'stats_period_s': 5.0,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        for f, v in PoseCheckConfig().__dict__.items():
            self.declare_parameter('checks.' + f, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.g = g

        self.detector = ArucoMarkerDetector(ArucoConfig(
            dictionary=g('dictionary'), target_id=int(g('target_id')), corner_refinement=g('corner_refinement'),
            edge_support=bool(g('edge_support')), lost_after_frames=int(g('lost_after_frames'))))
        self.monitor = TargetMonitor(LABEL, int(g('target_id')), int(g('lost_after_frames')))
        self.checks = PoseCheckConfig(**{f: g('checks.' + f) for f in PoseCheckConfig().__dict__})
        side = float(g('marker_side_m'))
        try:
            self.model = MarkerModel(side, g('dictionary'), int(g('target_id')))
        except ValueError as e:
            self.model = None
            self.get_logger().error(f'{e}. Detection runs, but every pose is reported invalid (marker_side_not_set).')
        self.estimator = MarkerPoseEstimator(self.model, g('method'), self.checks) if self.model else None
        self.compare = (MarkerPoseEstimator(self.model, g('compare_method'), self.checks)
                        if self.model and g('compare_method') else None)
        fname = g('filter')
        fkw = {'ema': {'alpha': g('filter_alpha')}, 'window': {'n': int(g('filter_window'))},
               'one_euro': {'min_cutoff_hz': g('filter_min_cutoff_hz'), 'beta_t': g('filter_beta_t'),
                            'beta_r': g('filter_beta_r')}}.get(fname, {})
        self.filter = make_filter(fname, **fkw)
        self.bridge = CvBridge()
        self.camera = None
        self._cam_key = None
        self.desired = None

        img_qos = QoSProfile(depth=int(g('qos_depth')), history=HistoryPolicy.KEEP_LAST,
                             reliability=(ReliabilityPolicy.RELIABLE if g('reliability') == 'reliable'
                                          else ReliabilityPolicy.BEST_EFFORT))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_pose = self.create_publisher(PoseStamped, '/perception/aruco/marker_pose', 10)
        self.pub_filt = (self.create_publisher(PoseStamped, '/perception/aruco/marker_pose_filtered', 10)
                         if fname != 'none' else None)
        self.pub_des = self.create_publisher(PoseStamped, '/perception/aruco/marker_pose_desired', latched)
        self.pub_status = self.create_publisher(DiagnosticArray, '/perception/aruco/pose_status', 10)
        self.pub_debug = (self.create_publisher(Image, '/perception/aruco/pose_debug_image', 2)
                          if g('publish_debug_image') else None)
        self.tf = TransformBroadcaster(self) if g('publish_tf') else None
        self.tf_static = StaticTransformBroadcaster(self) if g('publish_tf') else None

        if g('intrinsics_source') == 'file':
            self._set_camera(load_camera_info_yaml(g('camera_info_file')), g('expected_frame_id'),
                             f"file:{g('camera_info_file')}")
        elif g('intrinsics_source') == 'camera_info_topic':
            self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, img_qos)
        else:
            raise ValueError("intrinsics_source must be 'camera_info_topic' or 'file'")
        if g('desired_pose_file') and self.model:
            self._set_desired(DP.load(g('desired_pose_file'), side, g('dictionary'), int(g('target_id'))))
        self.create_subscription(Image, g('image_topic'), self.on_image, img_qos)
        self.create_service(Trigger, '~/teach_desired_pose', self.on_teach)
        self.teach = None

        self._log = None
        if g('log_path'):
            fh = open(g('log_path'), 'w', newline='', buffering=1 << 16)
            fields = records.FIELDS + ['cmp_' + k for k in records.FIELDS if k in (
                'valid', 'reasons', 'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw', 'rms_px')] + ['receive_age_ms', 'convert_ms']
            self._log = (fh, csv.DictWriter(fh, fields, restval=''))
            self._log[1].writeheader()
        self._t_last, self._rate, self._stats = None, float('nan'), []
        self.create_timer(float(g('stats_period_s')), self.report)
        self.get_logger().info(
            f"marker {g('dictionary')} id {g('target_id')} side {side} m, method {g('method')}"
            f"{' (+' + g('compare_method') + ' logged)' if self.compare else ''}, filter {fname}, "
            f"intrinsics {g('intrinsics_source')}, rectified {g('image_is_rectified')}")

    # ---------------------------------------------------------------- calibration / desired pose
    def _set_camera(self, intr: CameraIntrinsics, frame_id: str, source: str):
        try:
            self.camera = camera_for_pnp(intr, frame_id, source, bool(self.g('image_is_rectified')))
        except CalibrationError as e:
            self.camera = None
            self.get_logger().error(f'calibration refused: {e}', throttle_duration_sec=5.0)

    def on_info(self, msg: CameraInfo):
        key = (msg.width, msg.height, tuple(msg.k), tuple(msg.d), tuple(msg.p), msg.distortion_model, msg.header.frame_id)
        if key == self._cam_key:
            return
        self._cam_key = key
        intr = CameraIntrinsics(msg.width, msg.height, list(msg.k), list(msg.d), msg.distortion_model or 'plumb_bob',
                                list(msg.r), list(msg.p))
        self._set_camera(intr, msg.header.frame_id, f"camera_info_topic:{self.g('camera_info_topic')}")
        if self.camera:
            self.get_logger().info(f'intrinsics {msg.width}x{msg.height} fx={msg.k[0]:.2f} fy={msg.k[4]:.2f} '
                                   f'cx={msg.k[2]:.2f} cy={msg.k[5]:.2f} D={list(np.round(msg.d, 5))} '
                                   f'frame={msg.header.frame_id}')

    def _set_desired(self, dp: DP.DesiredPose):
        self.desired = dp
        hdr = PoseStamped().header
        hdr.stamp = self.get_clock().now().to_msg()
        self.pub_des.publish(_pose_msg(hdr, dp.T_camdes_marker, self.g('desired_frame')))
        if self.tf_static:
            self.tf_static.sendTransform(_tf_msg(hdr.stamp, self.g('marker_frame'), self.g('desired_frame'),
                                                 dp.T_marker_camdes))
        t = dp.T_camdes_marker[:3, 3]
        self.get_logger().info(f'desired pose ({dp.method}): marker at {np.round(1e3 * t, 1)} mm in the desired camera frame')

    def on_teach(self, req, resp):
        if self.model is None:
            resp.success, resp.message = False, 'marker_side_m is not set'
            return resp
        self.teach = DP.TeachSession(int(self.g('teach_samples')), float(self.g('teach_max_translation_std_m')),
                                     float(self.g('teach_max_rotation_rms_deg')),
                                     max_translation_drift_m=float(self.g('teach_max_translation_drift_m')),
                                     max_rotation_drift_deg=float(self.g('teach_max_rotation_drift_deg')))
        resp.success, resp.message = True, f'collecting {self.teach.n} consecutive valid poses: keep camera and marker still'
        self.get_logger().info(resp.message)
        return resp

    def _teach_step(self, res):
        self.teach.add(res.T_cam_marker if res.valid else None, res.stamp)
        if not self.teach.done:
            return
        session, self.teach = self.teach, None
        try:
            dp = session.result(self.model.side_m, self.model.dictionary, self.model.marker_id, self.camera.metadata())
        except ValueError as e:
            self.get_logger().error(f'teach failed: {e}')
            return
        name = f"desired_pose_{dt.datetime.now().strftime('%Y%m%d_%H%M%S')}.yaml"
        path = dp.save(Path(self.g('desired_save_dir')).expanduser() / name)
        self._set_desired(dp)
        self.get_logger().info(f'desired pose taught from {dp.teach["samples"]} samples '
                               f'(t std {np.round(1e3 * np.array(dp.teach["translation_std_m"]), 2)} mm, '
                               f'rot rms {dp.teach["rotation_rms_deg"]:.3f} deg), saved to {path}')

    # ---------------------------------------------------------------- per image
    def on_image(self, msg: Image):
        t_cb = self.get_clock().now().nanoseconds * 1e-9
        p0 = time.perf_counter()
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        p1 = time.perf_counter()
        frame = self.detector.detect(img, stamp=stamp, frame_id=msg.header.frame_id)
        try:
            state = self.monitor.update(frame)
        except ValueError:
            self.monitor = TargetMonitor(LABEL, int(self.g('target_id')), int(self.g('lost_after_frames')))
            state = self.monitor.update(frame)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.estimator is None:
            res = PoseResult(stamp, msg.header.frame_id, self.g('method'), False, ('marker_side_not_set',),
                             target_status=state.status.value)
        else:
            res = self.estimator.estimate(state, (msg.width, msg.height), msg.header.frame_id, self.camera, now)
        cmp = (self.compare.estimate(state, (msg.width, msg.height), msg.header.frame_id, self.camera, now)
               if self.compare else None)
        proc = time.perf_counter() - p0

        if res.valid:
            self.pub_pose.publish(_pose_msg(msg.header, res.T_cam_marker))
            if self.pub_filt is not None:
                self.pub_filt.publish(_pose_msg(msg.header, self.filter.update(res.T_cam_marker, stamp)))
            if self.tf:
                self.tf.sendTransform(_tf_msg(msg.header.stamp, msg.header.frame_id, self.g('marker_frame'), res.T_cam_marker))
        elif state.lost:
            self.filter.reset()
        if self.teach is not None:
            self._teach_step(res)

        if self._t_last is not None and stamp > self._t_last:
            r = 1.0 / (stamp - self._t_last)
            self._rate = r if not np.isfinite(self._rate) else 0.9 * self._rate + 0.1 * r
        self._t_last = stamp
        self._publish_status(msg.header, res, proc, now - stamp)
        if self.pub_debug is not None and self.pub_debug.get_subscription_count() > 0 and self.camera is not None:
            vis = draw_pose(img, frame, state, res, self.model, self.camera.K, self.camera.D, self.desired,
                            {'rate_hz': self._rate, 'processing_ms': 1e3 * proc, 'age_ms': 1e3 * (now - stamp)})
            out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            out.header = msg.header
            self.pub_debug.publish(out)
        if self._log is not None:
            row = records.row(res, state.detection.keypoints if state.detection else None, proc)
            if cmp is not None:
                cr = records.row(cmp)
                row.update({'cmp_' + k: cr[k] for k in ('valid', 'reasons', 'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw', 'rms_px')})
            row['receive_age_ms'] = f'{1e3 * (t_cb - stamp):.3f}'
            row['convert_ms'] = f'{1e3 * (p1 - p0):.3f}'
            self._log[1].writerow(row)
        self._stats.append((res.valid, proc, now - stamp))

    def _publish_status(self, header, res, proc, age):
        st = DiagnosticStatus(name='aruco_pose', hardware_id=header.frame_id)
        st.level = DiagnosticStatus.OK if res.valid else (DiagnosticStatus.WARN if res.target_status == 'not_found'
                                                          else DiagnosticStatus.ERROR)
        st.message = 'valid' if res.valid else ' '.join(res.reasons)
        kv = {'valid': res.valid, 'reasons': ' '.join(res.reasons), 'warnings': ' '.join(res.warnings),
              'target_status': res.target_status, 'recovered': res.recovered, 'method': res.method,
              'chosen_by': res.chosen_by, 'stamp': f'{res.stamp:.6f}' if res.stamp is not None else '',
              'processing_ms': f'{1e3 * proc:.3f}', 'image_age_ms': f'{1e3 * age:.3f}', 'rate_hz': f'{self._rate:.2f}'}
        if res.candidate is not None:
            kv.update(reproj_rms_px=f'{res.candidate.rms_px:.4f}', reproj_max_px=f'{np.max(res.candidate.reproj_px):.4f}')
        if res.ambiguity is not None:
            kv.update(ambiguous=res.ambiguity.ambiguous,
                      ambiguity_ratio='' if res.ambiguity.ratio is None else f'{res.ambiguity.ratio:.3f}')
        if res.edge_support is not None:
            kv['edge_support'] = f'{res.edge_support:.3f}'
        if res.valid and self.desired is not None:
            _, dtr, drot = DP.pose_difference(res.T_cam_marker, self.desired.T_camdes_marker)
            kv.update(desired_camera_offset_m=f'{dtr:.5f}', desired_rotation_diff_deg=f'{np.degrees(drot):.3f}',
                      desired_marker_offset_m=f'{DP.marker_offset(res.T_cam_marker, self.desired.T_camdes_marker):.5f}')
        st.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
        arr = DiagnosticArray(header=header)
        arr.status = [st]
        self.pub_status.publish(arr)

    def report(self):
        if not self._stats:
            self.get_logger().info('no image yet', throttle_duration_sec=10.0)
            return
        v = np.array([s[0] for s in self._stats])
        p = 1e3 * np.array([s[1] for s in self._stats])
        a = 1e3 * np.array([s[2] for s in self._stats])
        self.get_logger().info(f'{len(v)} images, valid {v.mean():.1%}, rate {self._rate:.1f} Hz | processing median '
                               f'{np.median(p):.2f} ms p95 {np.percentile(p, 95):.2f} ms | age median {np.median(a):.1f} ms')
        self._stats = []

    def close(self):
        if self._log is not None:
            self._log[0].close()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoPoseEstimatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:                 # a callback published while Ctrl-C was shutting the context down
        if rclpy.ok():
            raise
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
