"""PBVS DRY RUN: runs the imported controller live on our perception, and shows what it WOULD command.

NO ROBOT COMMAND: this node publishes only on /pbvs/dry_run/* (checked at start-up and by a test); it has no
publisher on any ros2_control / UR controller topic and never switches controllers.

Subscribes
  /perception/aruco/marker_pose   geometry_msgs/PoseStamped      valid T_cam_marker (image stamp)
  /perception/aruco/pose_status   diagnostic_msgs/DiagnosticArray every image: an invalid status drops the pose at once
  /camera/color/camera_info       sensor_msgs/CameraInfo          K for the projected centre / corners
  /joint_states                   sensor_msgs/JointState          optional (UR driver); without it a NOMINAL q is used
                                                                  for the Jacobian and joint velocities are not shown
  /perception/aruco/pose_debug_image (window only)
Publishes (dry run only)
  /pbvs/dry_run/status            diagnostic_msgs/DiagnosticArray  status, errors, ages, rates, stop reason
  /pbvs/dry_run/camera_twist      geometry_msgs/TwistStamped       computed camera twist (camera optical frame)
  /pbvs/dry_run/joint_velocities  sensor_msgs/JointState           computed dq (velocity field), only with fresh joints
All times: ROS clock (= image and joint-state stamps). Window keys: q close, r reset the T_base_marker statistics.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState

import ur3e_control.core.ur3e_kinematics as K
from ur3e_geometry.transforms import angle_between, average_transforms, quat_to_matrix
from ur3e_pbvs.core.adapter import MeasurementBuffer, desired_depth_from_pose, target_from_pose
from ur3e_pbvs.core.object_servo_controller import R_DESIRED_CAM_MARKER, UR3eObjectVisualServoController

DRY_RUN_PREFIX = '/pbvs/dry_run/'
Q_NOMINAL_DEG = [-90.0, -112.0, -68.0, -90.0, 90.0, 0.0]
CTRL_KEYS = ('gain', 'control_depth', 'control_yaw', 'max_joint_speed_deg_s', 'max_joint_accel_deg_s2', 'damping_dls',
             'deadband_xy_m', 'deadband_z_m', 'deadband_yaw_deg', 'deadband_tilt_deg', 'realign_factor',
             'max_target_age_s', 'max_joint_age_s', 'clock_tolerance_s', 'pbvs_coupling')


def _stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


class Rate:
    def __init__(self):
        self.t = []

    def tick(self, t):
        self.t.append(t)
        self.t = self.t[-120:]

    def hz(self, now):
        r = [x for x in self.t if now - x < 1.0]
        return (len(r) - 1) / (r[-1] - r[0]) if len(r) > 2 and r[-1] > r[0] else 0.0


class PbvsDryRun(Node):
    def __init__(self):
        super().__init__('pbvs_dry_run')
        d = dict(mode='PBVS', pbvs_coupling=False, gain=0.8, control_depth=True, control_yaw=True,
                 max_joint_speed_deg_s=12.0, max_joint_accel_deg_s2=25.0, damping_dls=0.045, deadband_xy_m=0.002,
                 deadband_z_m=0.002, deadband_yaw_deg=1.0, deadband_tilt_deg=1.0, realign_factor=2.0,
                 max_target_age_s=0.10, max_joint_age_s=0.05, clock_tolerance_s=0.02, control_rate_hz=100.0,
                 desired_pose_file='', kinematics_file='', handeye_file='', marker_side_m=0.035,
                 show_window=True, log_path='')
        for k, v in d.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.g = g
        if g('mode') != 'PBVS':
            raise ValueError('pbvs_dry_run supports mode PBVS only')

        # calibration: explicit and logged; default = INSTALLED files (ur3e_bringup/config/calibration/README.md)
        kin_def, he_def = K.installed_calibration_paths()
        src = K.load_calibration(g('kinematics_file') or kin_def, g('handeye_file') or he_def)
        self.calib_label = 'PRELIMINARY' if '/preliminary/' in src['kinematics'] + src['handeye'] else 'installed 30/11/2026'
        self.get_logger().warn(f'calibration {self.calib_label}: kinematics {src["kinematics"]}, hand-eye {src["handeye"]}')

        # desired pose: our desired-pose management, canonical form only [C6]
        from ament_index_python.packages import get_package_share_directory
        from ur3e_pose_estimation.core.desired import load as load_desired
        dfile = g('desired_pose_file') or str(Path(get_package_share_directory('ur3e_pbvs')) / 'config' / 'desired_pose_200mm.yaml')
        des = load_desired(dfile, float(g('marker_side_m')), 'DICT_4X4_50', 0)
        self.z_des = desired_depth_from_pose(des.T_camdes_marker)
        self.get_logger().info(f'desired pose: t* = [0, 0, {1e3 * self.z_des:.1f}] mm, R* = diag(1, -1, -1) ({dfile})')

        self.ctrl = UR3eObjectVisualServoController(mode='PBVS', desired_z_m=self.z_des,
                                                    **{k: g(k) for k in CTRL_KEYS})
        self.law = 'coupled (experimental)' if g('pbvs_coupling') else 'original'
        self.buf = MeasurementBuffer()
        self.K = None
        self.img_size = (640, 480)
        self.q = None
        self.q_stamp = None
        self.rates = {k: Rate() for k in ('pose', 'status', 'control', 'joints')}
        self.last = None
        self.base_marker = []
        self.bm_stats = None
        self.image = None
        self.image_msg = None
        self.bridge = None

        best = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, '/perception/aruco/marker_pose', self.on_pose, best)
        self.create_subscription(DiagnosticArray, '/perception/aruco/pose_status', self.on_status, best)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, best)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        if g('show_window'):   # display only: best effort, latest frame, converted only when drawn (the window
            # must not delay the pose subscription; measured 30/11: reliable + per-frame conversion -> stale poses)
            self.create_subscription(Image, '/perception/aruco/pose_debug_image', self.on_image,
                                     QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub_status = self.create_publisher(DiagnosticArray, DRY_RUN_PREFIX + 'status', 10)
        self.pub_twist = self.create_publisher(TwistStamped, DRY_RUN_PREFIX + 'camera_twist', 10)
        self.pub_dq = self.create_publisher(JointState, DRY_RUN_PREFIX + 'joint_velocities', 10)
        for pub in (self.pub_status, self.pub_twist, self.pub_dq):      # dry run: never anything else
            assert pub.topic_name.startswith(DRY_RUN_PREFIX), pub.topic_name
        self.log = None
        if g('log_path'):
            f = open(g('log_path'), 'w', newline='')
            self.log = (f, csv.writer(f))
            self.log[1].writerow(['t', 'status', 'stop_reason', 'pose_age_ms', 'joint_age_ms', 'tx_mm', 'ty_mm', 'tz_mm',
                                  'ex_mm', 'ey_mm', 'ez_mm', 'tilt_deg', 'yaw_deg', 'rot_err_deg', 'vx', 'vy', 'vz',
                                  'wx', 'wy', 'wz'] + [f'dq{i}_deg_s' for i in range(1, 7)] + ['joints_fresh']
                                 + [f'q{i}' for i in range(1, 7)] + ['bm_x', 'bm_y', 'bm_z', 'bm_qx', 'bm_qy', 'bm_qz', 'bm_qw'])
        self.tick = 0
        self.create_timer(1.0 / float(g('control_rate_hz')), self.step)
        self.get_logger().warn('DRY RUN: publishing only on /pbvs/dry_run/*; no robot command.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- inputs
    def on_pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = quat_to_matrix([o.x, o.y, o.z, o.w]), [p.x, p.y, p.z]
        self.buf.on_pose(T, _stamp(m.header))
        self.rates['pose'].tick(self.now())

    def on_status(self, m):
        if not m.status:
            return
        kv = {k.key: k.value for k in m.status[0].values}
        self.buf.on_status(kv.get('valid') == 'True', _stamp(m.header), kv.get('reasons', '') or 'target_invalid')
        self.rates['status'].tick(self.now())

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)
        self.img_size = (m.width, m.height)

    def on_joints(self, m):
        pos = dict(zip(m.name, m.position))
        try:
            self.q = [float(pos[n]) for n in K.UR3E_JOINT_NAMES]
        except KeyError:
            return
        self.q_stamp = _stamp(m.header) if (m.header.stamp.sec or m.header.stamp.nanosec) else self.now()
        self.rates['joints'].tick(self.now())

    def on_image(self, m):
        self.image_msg = m

    # ---------------------------------------------------------------- control step (100 Hz)
    def step(self):
        now = self.now()
        self.rates['control'].tick(now)
        T, stamp = self.buf.latest()
        tgt = target_from_pose(T, stamp, self.K, self.img_size, float(self.g('marker_side_m'))) \
            if (T is not None and self.K is not None) else None
        joints_fresh = self.q is not None and abs(now - self.q_stamp) <= float(self.g('max_joint_age_s'))
        if self.q is not None:
            res = self.ctrl.compute_step(self.q, tgt, now=now, joint_stamp=self.q_stamp)
        else:   # no joint states: nominal q, twist only (joint velocities not meaningful)
            res = self.ctrl.compute_step(list(np.radians(Q_NOMINAL_DEG)), tgt, now=now)
        self.last = (now, T, stamp, res, joints_fresh)
        if T is not None and self.q is not None and joints_fresh and self.tick % 10 == 0:   # 10 Hz samples
            p, R, _, _ = K.compute_ur3e_fk_base_link(self.q)
            Tb = np.eye(4)
            Tb[:3, :3], Tb[:3, 3] = R @ K.R_TOOL0_CAM_CALIB, p + R @ K.T_TOOL0_CAM_CALIB
            self.base_marker.append(Tb @ T)
            self.base_marker = self.base_marker[-600:]                  # last 60 s
        self.publish(now, T, stamp, res, joints_fresh)
        self.tick += 1
        if self.g('show_window') and self.tick % 5 == 0:      # window at 20 Hz
            self.draw()

    def errors(self, T):
        if T is None:
            return None
        R = T[:3, :3]
        e = 1e3 * (T[:3, 3] - [0, 0, self.z_des])
        tilt = math.degrees(math.acos(float(np.clip(-R[2, 2], -1, 1))))
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        return e, tilt, yaw, math.degrees(angle_between(R, R_DESIRED_CAM_MARKER))

    def publish(self, now, T, stamp, res, joints_fresh):
        st = DiagnosticStatus(name='pbvs_dry_run', hardware_id='DRY_RUN')
        st.level = DiagnosticStatus.OK if res.status in ('ALIGNED', 'TRACKING_PBVS') else DiagnosticStatus.WARN
        st.message = f'{res.status} {res.stop_reason}'.strip()
        kv = dict(status=res.status, stop_reason=res.stop_reason, law=self.law, dry_run=True,
                  pose_age_ms='' if stamp is None else f'{1e3 * (now - stamp):.1f}',
                  joint_age_ms='' if self.q_stamp is None else f'{1e3 * (now - self.q_stamp):.1f}',
                  joints='fresh' if (self.q is not None and joints_fresh) else ('stale' if self.q is not None else 'none (nominal q)'),
                  perception_hz=f'{self.rates["pose"].hz(now):.1f}', control_hz=f'{self.rates["control"].hz(now):.1f}')
        er = self.errors(T)
        if er:
            kv.update(ex_mm=f'{er[0][0]:.2f}', ey_mm=f'{er[0][1]:.2f}', ez_mm=f'{er[0][2]:.2f}', tilt_deg=f'{er[1]:.2f}',
                      yaw_deg=f'{er[2]:.2f}', rot_err_deg=f'{er[3]:.2f}')
        st.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_status.publish(arr)
        tw = TwistStamped()
        tw.header.stamp = arr.header.stamp
        tw.header.frame_id = 'camera_color_optical_frame'
        (tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z,
         tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z) = [float(v) for v in res.camera_twist]
        self.pub_twist.publish(tw)
        if self.q is not None and joints_fresh:
            js = JointState()
            js.header.stamp = arr.header.stamp
            js.name = list(K.UR3E_JOINT_NAMES)
            js.velocity = [float(v) for v in res.joint_velocities_rad_s]
            self.pub_dq.publish(js)
        if self.log:
            e = er or ([np.nan] * 3, np.nan, np.nan, np.nan)
            t = [np.nan] * 3 if T is None else list(1e3 * T[:3, 3])
            q = self.q if self.q is not None else [np.nan] * 6
            bm = [np.nan] * 7
            if T is not None and self.q is not None and joints_fresh:
                from ur3e_geometry.transforms import matrix_to_quat
                pf, Rf, _, _ = K.compute_ur3e_fk_base_link(self.q)
                Rb, pb = Rf @ K.R_TOOL0_CAM_CALIB @ T[:3, :3], pf + Rf @ (K.R_TOOL0_CAM_CALIB @ T[:3, 3] + K.T_TOOL0_CAM_CALIB)
                bm = [*pb, *matrix_to_quat(Rb)]
            self.log[1].writerow([f'{now:.4f}', res.status, res.stop_reason, kv['pose_age_ms'], kv['joint_age_ms'], *t,
                                  *e[0], e[1], e[2], e[3], *res.camera_twist, *res.joint_speeds_deg_s, int(joints_fresh),
                                  *q, *bm])

    # ---------------------------------------------------------------- window
    def draw(self):
        import cv2
        now, T, stamp, res, joints_fresh = self.last
        if self.image_msg is not None:
            if self.bridge is None:
                import cv_bridge
                self.bridge = cv_bridge.CvBridge()
            self.image, self.image_msg = self.bridge.imgmsg_to_cv2(self.image_msg, 'bgr8'), None
        img = self.image if self.image is not None else np.zeros((480, 640, 3), np.uint8)
        img = cv2.resize(img, (800, 600))
        panel = np.full((600, 560, 3), 25, np.uint8)
        col = {'ALIGNED': (80, 255, 80), 'TRACKING_PBVS': (0, 220, 255)}.get(res.status, (80, 80, 255))
        L = [(f'DRY RUN - NO ROBOT COMMAND    law: {self.law}', (255, 255, 255)),
             (f'status: {res.status}  {res.stop_reason}', col),
             (f'perception {self.rates["pose"].hz(now):5.1f} Hz   control {self.rates["control"].hz(now):5.1f} Hz   '
              f'joints {self.rates["joints"].hz(now):5.0f} Hz', (220, 220, 220)),
             ('pose age ' + ('-' if stamp is None else f'{1e3 * (now - stamp):5.1f} ms') + '   joint age ' +
              ('none: NOMINAL q' if self.q_stamp is None else f'{1e3 * (now - self.q_stamp):5.1f} ms'), (220, 220, 220)),
             ('', 0)]
        er = self.errors(T)
        if er:
            t = 1e3 * T[:3, 3]
            L += [(f'current  t = [{t[0]:7.1f} {t[1]:7.1f} {t[2]:7.1f}] mm', (255, 255, 255)),
                  (f'desired  t = [    0.0     0.0 {1e3 * self.z_des:7.1f}] mm, R* = diag(1,-1,-1)', (255, 120, 230)),
                  (f'error    t = [{er[0][0]:7.1f} {er[0][1]:7.1f} {er[0][2]:7.1f}] mm  |e| {np.linalg.norm(er[0]):6.1f}', col),
                  (f'error    tilt {er[1]:5.2f} deg  yaw {er[2]:6.2f} deg  total {er[3]:5.2f} deg', col)]
        else:
            L += [('no valid pose: ' + self.buf.last_reason, (80, 80, 255))] + [('', 0)] * 3
        tw = res.camera_twist
        L += [('', 0), (f'twist v = [{1e3 * tw[0]:6.1f} {1e3 * tw[1]:6.1f} {1e3 * tw[2]:6.1f}] mm/s', (255, 255, 255)),
              (f'      w = [{math.degrees(tw[3]):6.2f} {math.degrees(tw[4]):6.2f} {math.degrees(tw[5]):6.2f}] deg/s', (255, 255, 255))]
        if self.q is not None and joints_fresh:
            L += [('dq [deg/s] = ' + ' '.join(f'{v:5.1f}' for v in res.joint_speeds_deg_s), (255, 255, 255))]
        else:
            L += [('dq: n/a (no fresh joint states)', (150, 150, 150))]
        L += [('', 0)]
        if len(self.base_marker) > 10:
            if self.tick % 100 == 0 or self.bm_stats is None:            # statistics once per second (not per frame)
                Tm, _, _ = average_transforms(self.base_marker)
                dev_t = max(np.linalg.norm(Tb[:3, 3] - Tm[:3, 3]) for Tb in self.base_marker)
                dev_r = max(math.degrees(angle_between(Tb[:3, :3], Tm[:3, :3])) for Tb in self.base_marker)
                self.bm_stats = (Tm, dev_t, dev_r)
            Tm, dev_t, dev_r = self.bm_stats
            p = 1e3 * Tm[:3, 3]
            L += [(f'T_base_marker = [{p[0]:6.1f} {p[1]:6.1f} {p[2]:6.1f}] mm  (n={len(self.base_marker)})', (255, 255, 255)),
                  (f'  spread: max {1e3 * dev_t:5.1f} mm, {dev_r:4.2f} deg (hand-eye check, r = reset)', (255, 255, 255))]
        else:
            L += [('T_base_marker: needs joint states (hand-eye check)', (150, 150, 150))]
        L += [('', 0), (f'calibration: {self.calib_label}', (0, 165, 255)), ('keys: q close, r reset', (150, 150, 150))]
        for i, (txt, c) in enumerate(L):
            if txt:
                cv2.putText(panel, txt, (10, 26 + 27 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
        cv2.imshow('PBVS dry run (no robot command)', np.hstack([img, panel]))
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            raise KeyboardInterrupt
        if k == ord('r'):
            self.base_marker, self.bm_stats = [], None

    def close(self):
        if self.log:
            self.log[0].close()


def main(args=None):
    rclpy.init(args=args)
    node = PbvsDryRun()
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
