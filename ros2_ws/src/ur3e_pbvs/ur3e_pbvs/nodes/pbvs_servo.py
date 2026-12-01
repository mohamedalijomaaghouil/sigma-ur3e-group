"""PBVS SERVO: closes the loop on the UR3e. Starts DISARMED; commands the robot only while armed.

Command path (core/servo_safety.py): one short JointTrajectory segment per control step (q + dq·h at t = h,
h = 0.1 s) to /scaled_joint_trajectory_controller/joint_trajectory. If this node stops, the last segment ends
within h and the robot stops; the pendant speed slider scales the motion. No velocity controller, no controller
switch, no URScript. No GUI here (display: pbvs_monitor, separate process).

Arming (~/arm, std_srvs/SetBool data=true) is refused unless: calibration = INSTALLED files, desired pose loaded,
fresh joint states and a valid marker pose, External Control program running, scaled_joint_trajectory_controller
ACTIVE and no velocity/position forward controller active. The program/controller check is repeated at every armed
step: a pause or stop on the pendant disarms, so pressing play again does NOT resume the servo (re-arm needed).
Disarm (data=false, or any guard) sends a final segment ending at rest.
Guards (SessionGuards): camera travel / rotation from the arming pose, minimum marker distance, session time,
target lost > max_lost_s, ESTOP/SAFETY_LIMIT, stale joints, clock mismatch; ALIGNED for 1 s = task done.

Subscribes /perception/aruco/marker_pose, /perception/aruco/pose_status, /camera/color/camera_info, /joint_states,
           /io_and_status_controller/robot_program_running.
Publishes  /scaled_joint_trajectory_controller/joint_trajectory (ONLY while armed), /pbvs/servo/status.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import ur3e_control.core.ur3e_kinematics as K
from ur3e_geometry.transforms import angle_between, quat_to_matrix
from ur3e_pbvs.core.adapter import MeasurementBuffer, desired_depth_from_pose, target_from_pose
from ur3e_pbvs.core.object_servo_controller import R_DESIRED_CAM_MARKER, UR3eObjectVisualServoController
from ur3e_pbvs.core.servo_safety import GuardLimits, SessionGuards, command_path_ok, make_segment, stop_segment

TRAJ_TOPIC = '/scaled_joint_trajectory_controller/joint_trajectory'
STATUS_TOPIC = '/pbvs/servo/status'
PROGRAM_TOPIC = '/io_and_status_controller/robot_program_running'   # UR driver, latched, published on change
CTRL_KEYS = ('gain', 'control_depth', 'control_yaw', 'max_joint_speed_deg_s', 'max_joint_accel_deg_s2', 'damping_dls',
             'deadband_xy_m', 'deadband_z_m', 'deadband_yaw_deg', 'deadband_tilt_deg', 'realign_factor',
             'max_target_age_s', 'max_joint_age_s', 'clock_tolerance_s', 'pbvs_coupling')
GUARD_KEYS = ('min_marker_distance_m', 'max_camera_travel_m', 'max_camera_rotation_deg', 'max_session_s',
              'max_lost_s', 'aligned_done_s')


def _stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def _dur(s):
    return Duration(sec=int(s), nanosec=int(round((s - int(s)) * 1e9)))


class PbvsServo(Node):
    def __init__(self):
        super().__init__('pbvs_servo')
        d = dict(pbvs_coupling=False, gain=0.4, control_depth=True, control_yaw=True, max_joint_speed_deg_s=4.0,
                 max_joint_accel_deg_s2=25.0, damping_dls=0.045, deadband_xy_m=0.002, deadband_z_m=0.002,
                 deadband_yaw_deg=1.0, deadband_tilt_deg=1.0, realign_factor=2.0, max_target_age_s=0.10,
                 max_joint_age_s=0.05, clock_tolerance_s=0.02, control_rate_hz=100.0, segment_horizon_s=0.1,
                 min_marker_distance_m=0.15, max_camera_travel_m=0.20, max_camera_rotation_deg=45.0,
                 max_session_s=60.0, max_lost_s=1.0, aligned_done_s=1.0, desired_pose_file='', marker_side_m=0.035,
                 log_path='')
        for k, v in d.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.g = g
        src = K.load_calibration(*K.installed_calibration_paths())            # motion: INSTALLED files only
        if '/preliminary/' in src['kinematics'] + src['handeye']:
            raise RuntimeError('refusing to command the robot with PRELIMINARY calibration')
        self.get_logger().info(f'calibration: {src}')
        from ament_index_python.packages import get_package_share_directory
        from ur3e_pose_estimation.core.desired import load as load_desired
        dfile = g('desired_pose_file') or str(Path(get_package_share_directory('ur3e_pbvs')) / 'config' / 'desired_pose_200mm.yaml')
        self.z_des = desired_depth_from_pose(load_desired(dfile, float(g('marker_side_m')), 'DICT_4X4_50', 0).T_camdes_marker)
        self.ctrl_kw = {k: g(k) for k in CTRL_KEYS}
        self.ctrl = self.new_controller()
        self.limits = GuardLimits(**{k: float(g(k)) for k in GUARD_KEYS})
        self.buf = MeasurementBuffer()
        self.K, self.img_size, self.q, self.q_stamp = None, (640, 480), None, None
        self.armed, self.session_guards, self.disarm_reason, self.last_dq = False, None, 'not armed yet', np.zeros(6)
        self.res = None

        rel = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, '/perception/aruco/marker_pose', self.on_pose, rel)
        self.create_subscription(DiagnosticArray, '/perception/aruco/pose_status', self.on_status, rel)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, rel)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.program_running = None                                   # unknown until the driver says otherwise
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, PROGRAM_TOPIC, self.on_program, latched)
        self.pub_traj = self.create_publisher(JointTrajectory, TRAJ_TOPIC, 10)
        self.pub_status = self.create_publisher(DiagnosticArray, STATUS_TOPIC, 10)
        self.cli_list = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.ctrl_state, self.ctrl_state_t = {}, -1e9
        self.create_timer(1.0, self.poll_controllers)             # cached; checked at arming (no blocking call)
        self.create_service(SetBool, '~/arm', self.on_arm)
        self.log = None
        if g('log_path'):
            f = open(g('log_path'), 'w', newline='')
            self.log = (f, csv.writer(f))
            self.log[1].writerow(['t', 'armed', 'status', 'stop_reason', 'disarm_reason', 'pose_age_ms', 'joint_age_ms',
                                  'ex_mm', 'ey_mm', 'ez_mm', 'tilt_deg', 'yaw_deg', 'rot_err_deg', 'vx', 'vy', 'vz', 'wx', 'wy', 'wz']
                                 + [f'dq{i}_deg_s' for i in range(1, 7)] + [f'q{i}' for i in range(1, 7)] + ['cam_x', 'cam_y', 'cam_z'])
        self.create_timer(1.0 / float(g('control_rate_hz')), self.step)
        self.get_logger().warn(f'PBVS servo ready, DISARMED. desired z* = {1e3 * self.z_des:.0f} mm, gain {g("gain")}, '
                               f'max {g("max_joint_speed_deg_s")} deg/s. Arm: ros2 service call /pbvs_servo/arm std_srvs/srv/SetBool "{{data: true}}"')

    def new_controller(self):
        return UR3eObjectVisualServoController(mode='PBVS', desired_z_m=self.z_des, **self.ctrl_kw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- inputs
    def on_pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = quat_to_matrix([o.x, o.y, o.z, o.w]), [p.x, p.y, p.z]
        self.buf.on_pose(T, _stamp(m.header))

    def on_status(self, m):
        if m.status:
            kv = {k.key: k.value for k in m.status[0].values}
            self.buf.on_status(kv.get('valid') == 'True', _stamp(m.header), kv.get('reasons', '') or 'target_invalid')

    def on_info(self, m):
        self.K, self.img_size = np.array(m.k, float).reshape(3, 3), (m.width, m.height)

    def on_joints(self, m):
        pos = dict(zip(m.name, m.position))
        if all(n in pos for n in K.UR3E_JOINT_NAMES):
            self.q = [float(pos[n]) for n in K.UR3E_JOINT_NAMES]
            self.q_stamp = _stamp(m.header) if (m.header.stamp.sec or m.header.stamp.nanosec) else self.now()

    def on_program(self, m):
        self.program_running = bool(m.data)
        if self.armed and not self.program_running:
            self.disarm('External Control program stopped/paused')

    def cam_pose(self, q):
        p, R, _, _ = K.compute_ur3e_fk_base_link(q)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R @ K.R_TOOL0_CAM_CALIB, p + R @ K.T_TOOL0_CAM_CALIB
        return T

    # ---------------------------------------------------------------- arming
    def poll_controllers(self):
        if self.cli_list.service_is_ready():
            fut = self.cli_list.call_async(ListControllers.Request())
            fut.add_done_callback(self._on_controllers)

    def _on_controllers(self, fut):
        try:
            self.ctrl_state, self.ctrl_state_t = {c.name: c.state for c in fut.result().controller}, self.now()
        except Exception:                                   # noqa: BLE001
            pass

    def controllers_ok(self):
        return command_path_ok(self.ctrl_state, self.now() - self.ctrl_state_t, self.program_running)

    def on_arm(self, req, resp):
        if not req.data:
            self.disarm('operator')
            resp.success, resp.message = True, 'disarmed'
            return resp
        now = self.now()
        T, stamp = self.buf.latest()
        reasons = []
        if self.q is None or now - self.q_stamp > float(self.g('max_joint_age_s')):
            reasons.append('no fresh joint states')
        if T is None or now - stamp > float(self.g('max_target_age_s')):
            reasons.append('no valid fresh marker pose')
        if self.K is None:
            reasons.append('no camera_info')
        if T is not None and np.linalg.norm(T[:3, 3]) < self.limits.min_marker_distance_m:
            reasons.append('too close to the marker')
        ok, why = self.controllers_ok()
        if not ok:
            reasons.append(why)
        if reasons:
            resp.success, resp.message = False, 'refused: ' + '; '.join(reasons)
            self.get_logger().warn(resp.message)
            return resp
        self.ctrl = self.new_controller()                                  # fresh state (dq_prev = 0)
        self.session_guards = SessionGuards(self.limits, self.cam_pose(self.q), now)
        self.armed, self.disarm_reason = True, ''
        resp.success, resp.message = True, 'ARMED'
        self.get_logger().warn('ARMED: commanding the robot (scaled_joint_trajectory_controller)')
        return resp

    def disarm(self, reason):
        if self.armed and self.q is not None:
            pos, vel = stop_segment(self.q, self.last_dq, float(self.g('segment_horizon_s')))
            self.send(pos, vel, float(self.g('segment_horizon_s')))
        if self.armed:
            self.get_logger().warn(f'DISARMED: {reason}')
        self.armed, self.disarm_reason, self.last_dq = False, reason, np.zeros(6)

    def send(self, positions, velocities, t_s):
        msg = JointTrajectory()
        msg.joint_names = list(K.UR3E_JOINT_NAMES)          # header.stamp = 0: start now
        msg.points = [JointTrajectoryPoint(positions=[float(x) for x in positions],
                                           velocities=[float(x) for x in velocities], time_from_start=_dur(t_s))]
        self.pub_traj.publish(msg)

    # ---------------------------------------------------------------- control step
    def step(self):
        now = self.now()
        T, stamp = self.buf.latest()
        tgt = target_from_pose(T, stamp, self.K, self.img_size, float(self.g('marker_side_m'))) \
            if (T is not None and self.K is not None) else None
        if self.q is None:
            self.publish_status(now, T, stamp, None, None)
            return
        res = self.ctrl.compute_step(self.q, tgt, now=now, joint_stamp=self.q_stamp)
        self.res = res
        T_bc = self.cam_pose(self.q)
        if self.armed:
            ok, why = self.controllers_ok()                       # program paused / controller switched -> disarm
            reason = ('command path: ' + why) if not ok else self.session_guards.check(
                now, T_bc, None if T is None else float(np.linalg.norm(T[:3, 3])), res.status, res.stop_reason)
            if reason:
                self.disarm(reason)
            else:
                dq = np.asarray(res.joint_velocities_rad_s)
                pos, vel = make_segment(self.q, dq, float(self.g('segment_horizon_s')))
                self.send(pos, vel, float(self.g('segment_horizon_s')))
                self.last_dq = dq
        self.publish_status(now, T, stamp, res, T_bc)

    def publish_status(self, now, T, stamp, res, T_bc):
        st = DiagnosticStatus(name='pbvs_servo', hardware_id='ur3e')
        st.level = DiagnosticStatus.OK if self.armed else DiagnosticStatus.WARN
        st.message = ('ARMED ' if self.armed else 'DISARMED ') + (res.status if res else 'no joint states')
        kv = dict(armed=self.armed, disarm_reason=self.disarm_reason, status=res.status if res else '',
                  stop_reason=res.stop_reason if res else '', z_des_mm=f'{1e3 * self.z_des:.0f}',
                  pose_age_ms='' if stamp is None else f'{1e3 * (now - stamp):.1f}',
                  joint_age_ms='' if self.q_stamp is None else f'{1e3 * (now - self.q_stamp):.1f}')
        e = None
        if T is not None:
            R = T[:3, :3]
            e = (1e3 * (T[:3, 3] - [0, 0, self.z_des]), math.degrees(math.acos(float(np.clip(-R[2, 2], -1, 1)))),
                 math.degrees(math.atan2(R[1, 0], R[0, 0])), math.degrees(angle_between(R, R_DESIRED_CAM_MARKER)))
            kv.update(ex_mm=f'{e[0][0]:.1f}', ey_mm=f'{e[0][1]:.1f}', ez_mm=f'{e[0][2]:.1f}', tilt_deg=f'{e[1]:.2f}',
                      yaw_deg=f'{e[2]:.2f}', rot_err_deg=f'{e[3]:.2f}')
        if res:
            kv.update(twist=' '.join(f'{v:.4f}' for v in res.camera_twist),
                      dq_deg_s=' '.join(f'{v:.2f}' for v in res.joint_speeds_deg_s))
        kv['program_running'] = '' if self.program_running is None else str(self.program_running)
        kv['active_controllers'] = ' '.join(n for n, s_ in self.ctrl_state.items() if s_ == 'active')
        if self.armed and self.session_guards is not None and T_bc is not None:
            kv.update(camera_travel_mm=f'{1e3 * np.linalg.norm(T_bc[:3, 3] - self.session_guards.T0[:3, 3]):.1f}',
                      armed_s=f'{now - self.session_guards.t0:.1f}')
        st.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_status.publish(arr)
        if self.log and res is not None:
            ee = e or ([np.nan] * 3, np.nan, np.nan, np.nan)
            c = T_bc[:3, 3] if T_bc is not None else [np.nan] * 3
            self.log[1].writerow([f'{now:.4f}', int(self.armed), res.status, res.stop_reason, self.disarm_reason,
                                  kv['pose_age_ms'], kv['joint_age_ms'], *ee[0], ee[1], ee[2], ee[3], *res.camera_twist,
                                  *res.joint_speeds_deg_s, *self.q, *c])
            self.log[0].flush()                                   # a killed run keeps its log

    def close(self):
        was_armed = self.armed
        self.disarm('shutdown')
        self.get_logger().warn('shutdown: ' + ('stop segment sent' if was_armed else 'was disarmed, nothing sent'))
        if self.log:
            self.log[0].close()


def main(args=None):
    # own signal handling: on Ctrl+C or SIGTERM the node first sends the final stop segment, then shuts down.
    # Set explicitly: a process started in the background by a script (run_servo.sh, ros2 launch children)
    # inherits SIGINT = ignored, and SIGTERM's default would kill it without the stop segment (01/12/2026).
    import signal
    from rclpy.signals import SignalHandlerOptions

    def _stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PbvsServo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        try:
            if rclpy.ok():
                node.close()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
