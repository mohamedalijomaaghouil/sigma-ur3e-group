"""PBVS SERVO: closes the loop on the UR3e. Starts DISARMED; commands the robot only while armed.

Command path, command_mode = 'step' (default since 01/12/2026): stop-and-go PBVS. While armed and no step is
running, send ONE FollowJointTrajectory goal to scaled_joint_trajectory_controller: q + dq·T at t = T (T =
step_duration_s, end velocity 0), wait for its result, re-measure, repeat. Every step ends at rest, so if this node
dies the robot stops after the current step (<= max speed x T per joint). Disarm cancels the running step (the
controller holds position). Measured 01/12: single trajectories move the robot; the 100 Hz streaming below did not
(each 0.1 s piece is replaced after ~3 ms of trajectory time at 30 % slider and restarts from rest).
command_mode = 'blend' (smooth): every blend_period_s (0.2 s) a piece 'cruise at dq for blend_cruise_s (0.5 s), then
decelerate to rest over blend_stop_s (0.3 s)' replaces the previous one, so the robot keeps moving while the node runs
and stops by itself if it dies (<= dq x 0.65 s per joint). Disarm sends a piece decelerating to rest.
command_mode = 'stream' (did not move the robot, 01/12): one short JointTrajectory segment per control step (q + dq·h at t = h,
h = 0.1 s) to /scaled_joint_trajectory_controller/joint_trajectory.
Marker hidden (use_last_pose): PBVS continues on the last seen pose, kept static in the base frame and re-projected
with the current joints (core/target_memory.py), for up to max_blind_s; a new measurement takes over at once.
Self-collision (collision_check): 5 times a second the current state and the states +0.75 s / +1.5 s ahead along the
last commanded joint speeds are checked by MoveIt (/check_state_validity: UR3e URDF + SRDF, tool on tool0, scene
objects such as the cube twin). Arming needs a recent all-valid check; a predicted collision or a silent checker disarms.
Pendant speed slider scales all modes. No velocity controller, no controller switch, no URScript. No GUI here
(display: pbvs_monitor, separate process).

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
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionClient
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
from ur3e_pbvs.core.target_memory import TargetMemory
from ur3e_pbvs.core.servo_safety import (CollisionWatch, GuardLimits, SessionGuards, command_path_ok, lookahead_states,
                                         make_blend_piece, make_segment, stop_segment)

TRAJ_TOPIC = '/scaled_joint_trajectory_controller/joint_trajectory'
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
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
                 log_path='', command_mode='step', step_duration_s=0.5, min_step_deg=0.05,
                 blend_period_s=0.2, blend_cruise_s=0.5, blend_stop_s=0.3, use_last_pose=True, max_blind_s=10.0,
                 collision_check=True, collision_lookahead_s=[0.75, 1.5], collision_max_age_s=1.0, collision_rate_hz=5.0)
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
        self.memory = TargetMemory(float(g('max_blind_s')))
        self.target_source = 'none'
        self.K, self.img_size, self.q, self.q_stamp = None, (640, 480), None, None
        self.armed, self.session_guards, self.disarm_reason, self.last_dq = False, None, 'not armed yet', np.zeros(6)
        self.res = None
        self.goal_handle, self.step_busy, self.step_token, self.n_steps = None, False, 0, 0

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
        self.ac = ActionClient(self, FollowJointTrajectory, TRAJ_ACTION)
        if g('command_mode') not in ('step', 'blend', 'stream'):
            raise RuntimeError(f"command_mode must be step, blend or stream, got {g('command_mode')!r}")
        self.last_blend_t = -1e9
        self.collision = CollisionWatch(float(g('collision_max_age_s')))
        self.cli_valid = self.create_client(GetStateValidity, '/check_state_validity')
        if bool(g('collision_check')):
            self.create_timer(1.0 / float(g('collision_rate_hz')), self.check_collisions)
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
                                 + [f'dq{i}_deg_s' for i in range(1, 7)] + [f'q{i}' for i in range(1, 7)] + ['cam_x', 'cam_y', 'cam_z', 'target_source'])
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
        if self.q is not None and self.buf.latest()[1] == _stamp(m.header):      # accepted by the buffer: remember
            self.memory.remember(T, self.cam_pose(self.q), _stamp(m.header))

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

    def check_collisions(self):
        """Ask MoveIt about the current state and the look-ahead states (async; results feed self.collision)."""
        if self.q is None or not self.cli_valid.service_is_ready():
            return
        dq = self.last_dq if self.armed else np.zeros(6)
        horizons = [float(h) for h in self.g('collision_lookahead_s')] if self.armed else []
        states = lookahead_states(self.q, dq, horizons)
        batch = self.collision.new_batch(self.now(), len(states))
        for h, q in states:
            js = JointState(name=list(K.UR3E_JOINT_NAMES), position=[float(x) for x in q])
            req = GetStateValidity.Request(group_name='ur_manipulator', robot_state=RobotState(joint_state=js, is_diff=True))
            self.cli_valid.call_async(req).add_done_callback(lambda f, b=batch, h=h: self._on_validity(f, b, h))

    def _on_validity(self, fut, batch, horizon):
        r = fut.result()
        if r is None:
            return
        contacts = ', '.join(sorted({'/'.join(sorted((c.contact_body_1, c.contact_body_2))) for c in r.contacts}))
        self.collision.on_result(batch, horizon, bool(r.valid), contacts)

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
        if self.g('command_mode') == 'step' and not self.ac.server_is_ready():
            reasons.append('trajectory action server not available')
        if bool(self.g('collision_check')):
            ok, why = self.collision.check(now)
            if not ok:
                reasons.append(why)
        if reasons:
            resp.success, resp.message = False, 'refused: ' + '; '.join(reasons)
            self.get_logger().warn(resp.message)
            return resp
        self.ctrl = self.new_controller()                                  # fresh state (dq_prev = 0)
        self.session_guards = SessionGuards(self.limits, self.cam_pose(self.q), now)
        self.armed, self.disarm_reason, self.step_busy, self.n_steps = True, '', False, 0
        self.step_token += 1
        self.last_blend_t = -1e9
        resp.success, resp.message = True, 'ARMED'
        self.get_logger().warn(f"ARMED: commanding the robot (scaled_joint_trajectory_controller, mode {self.g('command_mode')})")
        return resp

    def disarm(self, reason):
        if self.armed and self.g('command_mode') == 'step':
            self.step_token += 1                                  # results of older steps are ignored
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()              # controller holds position
            self.goal_handle, self.step_busy = None, False
        elif self.armed and self.q is not None:
            h = float(self.g('blend_stop_s' if self.g('command_mode') == 'blend' else 'segment_horizon_s'))
            pos, vel = stop_segment(self.q, self.last_dq, h)
            self.send(pos, vel, h)
        if self.armed:
            self.get_logger().warn(f'DISARMED: {reason}')
        self.armed, self.disarm_reason, self.last_dq = False, reason, np.zeros(6)

    def send(self, positions, velocities, t_s):
        msg = JointTrajectory()
        msg.joint_names = list(K.UR3E_JOINT_NAMES)          # header.stamp = 0: start now
        msg.points = [JointTrajectoryPoint(positions=[float(x) for x in positions],
                                           velocities=[float(x) for x in velocities], time_from_start=_dur(t_s))]
        self.pub_traj.publish(msg)

    def send_blend(self, dq):
        """One blend piece (cruise then stop), replacing the previous one."""
        msg = JointTrajectory()
        msg.joint_names = list(K.UR3E_JOINT_NAMES)          # header.stamp = 0: start now
        for pos, vel, t in make_blend_piece(self.q, dq, float(self.g('blend_cruise_s')), float(self.g('blend_stop_s'))):
            msg.points.append(JointTrajectoryPoint(positions=[float(x) for x in pos], velocities=[float(x) for x in vel],
                                                   time_from_start=_dur(t)))
        self.pub_traj.publish(msg)
        self.n_steps, self.last_dq = self.n_steps + 1, np.asarray(dq, float)

    def send_step(self, dq):
        """One stop-and-go PBVS step: q + dq·T reached at T, at rest. Returns False if the step is negligible."""
        T = float(self.g('step_duration_s'))
        delta = np.asarray(dq, float) * T
        if not np.all(np.isfinite(delta)) or np.max(np.abs(np.degrees(delta))) < float(self.g('min_step_deg')):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(K.UR3E_JOINT_NAMES)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(a + b) for a, b in zip(self.q, delta)],
                                                       velocities=[0.0] * 6, time_from_start=_dur(T))]
        token = self.step_token
        self.step_busy, self.n_steps, self.last_dq = True, self.n_steps + 1, np.asarray(dq, float)
        self.ac.send_goal_async(goal).add_done_callback(lambda f: self._on_step_accepted(f, token))
        return True

    def _on_step_accepted(self, fut, token):
        gh = fut.result()
        if gh is None or not gh.accepted:
            if token == self.step_token:
                self.disarm('step rejected by the trajectory controller')
            return
        if token != self.step_token or not self.armed:           # disarmed meanwhile: stop it
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self._on_step_done(f, token))

    def _on_step_done(self, fut, token):
        if token != self.step_token:
            return
        self.goal_handle, self.step_busy = None, False
        r = fut.result()
        code = r.result.error_code if r is not None else None
        if code != 0 and self.armed:
            self.disarm(f'step failed: error_code {code} {r.result.error_string if r else ""}'.strip())

    # ---------------------------------------------------------------- control step
    def step(self):
        now = self.now()
        T, stamp = self.buf.latest()
        fresh = T is not None and now - stamp <= float(self.g('max_target_age_s'))
        self.target_source = 'measured' if fresh else 'none'
        if not fresh and self.q is not None and bool(self.g('use_last_pose')):
            T_pred, _ = self.memory.predict(self.cam_pose(self.q), now)    # marker hidden: last seen pose
            if T_pred is not None:
                T, stamp, self.target_source = T_pred, now, 'memory'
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
            if ok and bool(self.g('collision_check')):
                ok_c, why_c = self.collision.check(now)           # predicted self-collision / silent checker -> disarm
                if not ok_c:
                    ok, why = False, why_c
            reason = ('command path: ' + why) if not ok else self.session_guards.check(
                now, T_bc, None if T is None else float(np.linalg.norm(T[:3, 3])), res.status, res.stop_reason)
            if reason:
                self.disarm(reason)
            elif self.g('command_mode') == 'step':
                if not self.step_busy:                            # previous step finished: re-measured, next step
                    self.send_step(res.joint_velocities_rad_s)
            elif self.g('command_mode') == 'blend':
                if now - self.last_blend_t >= float(self.g('blend_period_s')):
                    self.send_blend(res.joint_velocities_rad_s)
                    self.last_blend_t = now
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
                  joint_age_ms='' if self.q_stamp is None else f'{1e3 * (now - self.q_stamp):.1f}',
                  target_source=self.target_source,
                  blind_s='' if self.memory.blind_s(now) is None else f'{self.memory.blind_s(now):.1f}')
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
        kv['steps'] = str(self.n_steps)
        c_ok, c_why = self.collision.check(now)
        kv['collision'] = 'off' if not bool(self.g('collision_check')) else ('ok' if c_ok else c_why)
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
                                  *res.joint_speeds_deg_s, *self.q, *c, self.target_source])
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
