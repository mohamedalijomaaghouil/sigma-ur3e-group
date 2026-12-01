"""Record flange poses for pivot calibration (read-only: never commands the robot).

The operator moves the robot by hand (freedrive on the pendant) so that the tool point stays in the
divot, releases it, then presses Enter here. Capture rules (stillness, freshness, synchronised and
optional controller frame): ur3e_calibration/core/capture.py. The file is rewritten after every pose.

Prerequisite (docs/TCP_CALIBRATION_PROTOCOL.md): the UR driver runs with the robot's factory
kinematic calibration (kinematics_params_file:=...). Pass the same file here; it is hashed into the
pose file. Without it the node refuses to start unless -p allow_nominal_kinematics:=true (the data
is then marked as nominal kinematics and cannot pass the hardware checks).

    ros2 run ur3e_calibration flange_pose_recorder --ros-args \
        -p output_file:=experiments/tcp/<run>/poses_A.yaml -p session:=<run> -p pivot_id:=A -p operator:=<name> \
        -p kinematics_params_file:=ros2_ws/src/ur3e_bringup/config/calibration/ur3e_kinematics.yaml

Keys: Enter = record, u = remove the last pose, q = save and quit.
Requires the UR driver (joint_states + robot_state_publisher) to be running.
"""
from __future__ import annotations

import datetime as dt
import hashlib
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ur3e_calibration.core.capture import CaptureLimits, Rejected, Sample, capture_pose
from ur3e_calibration.core.tcp_io import add_pose, check_flange_frame, load_pose_set, new_pose_set, save_pose_set


def _git_commit() -> str:
    try:
        return subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, check=True).stdout.strip()
    except Exception:
        return ''


def _is_nominal_default(path: Path) -> bool:
    """True if `path` is (a copy of) a ur_description default_kinematics.yaml."""
    if path.name == 'default_kinematics.yaml':
        return True
    try:
        from ament_index_python.packages import get_package_share_directory
        defaults = Path(get_package_share_directory('ur_description')) / 'config'
    except Exception:
        return False
    data = path.read_bytes()
    return any(f.read_bytes() == data for f in defaults.glob('*/default_kinematics.yaml'))


def kinematics_metadata(params_file: str, allow_nominal: bool) -> dict:
    """Which kinematic model TF uses, as declared by the operator (checked later against the controller)."""
    if not params_file:
        if not allow_nominal:
            raise SystemExit('set -p kinematics_params_file:=<ur_calibration output used by the driver> '
                             '(or -p allow_nominal_kinematics:=true for a dry run; such data cannot pass the hardware checks)')
        return {'model': 'nominal', 'params_file': '', 'sha256': '', 'robot_hash': ''}
    path = Path(params_file)
    if not path.is_file():
        raise SystemExit(f'kinematics_params_file {path} not found')
    if _is_nominal_default(path):
        raise SystemExit(f'{path} is the nominal ur_description model, not the robot calibration (ur_calibration output)')
    data = yaml.safe_load(path.read_text()) or {}
    robot_hash = str((data.get('kinematics') or {}).get('hash', ''))
    return {'model': 'calibrated', 'params_file': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'robot_hash': robot_hash}


class FlangePoseRecorder(Node):
    def __init__(self) -> None:
        super().__init__('flange_pose_recorder')
        d = self.declare_parameter
        d('output_file', '')
        d('append', False)                     # continue an existing file instead of refusing it
        d('base_frame', 'base')                # UR controller base; tool0_controller is a child of it
        d('flange_frame', 'tool0')             # the flange; never tool0_controller (TCP applied twice)
        d('controller_frame', 'tool0_controller')  # '' to disable; flange * active pendant TCP
        d('require_controller', False)
        d('kinematics_params_file', '')
        d('allow_nominal_kinematics', False)
        d('session', '')
        d('pivot_id', 'A')
        d('operator', '')
        d('notes', '')
        d('settle_s', 0.3)
        d('max_motion_m', 0.0002)
        d('max_motion_deg', 0.05)
        d('max_tf_age_s', 0.5)
        d('max_sync_s', 0.02)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        if not p('output_file'):
            raise SystemExit('set -p output_file:=<path>.yaml')
        self.path = Path(p('output_file'))
        self.base, self.flange, self.ctrl = p('base_frame'), p('flange_frame'), p('controller_frame')
        try:
            check_flange_frame(self.flange)
        except ValueError as e:
            raise SystemExit(str(e)) from None
        self.require_ctrl = bool(p('require_controller'))
        self.limits = CaptureLimits(settle_s=p('settle_s'), max_motion_m=p('max_motion_m'),
                                    max_motion_deg=p('max_motion_deg'), max_age_s=p('max_tf_age_s'),
                                    max_sync_s=p('max_sync_s'))
        kin = kinematics_metadata(p('kinematics_params_file'), p('allow_nominal_kinematics'))

        if self.path.exists():
            if not p('append'):
                raise SystemExit(f'{self.path} exists; use -p append:=true or another file')
            self.poses = yaml.safe_load(self.path.read_text())
            load_pose_set(self.path)  # validates the format
            if (self.poses['base_frame'], self.poses['flange_frame']) != (self.base, self.flange):
                raise SystemExit('existing file uses other frames')
            if (self.poses.get('kinematics') or {}).get('sha256') != kin['sha256']:
                raise SystemExit('existing file was recorded with another kinematic model')
        else:
            self.poses = new_pose_set(session=p('session'), pivot_id=p('pivot_id'), base_frame=self.base,
                                      flange_frame=self.flange, source='robot', operator=p('operator'),
                                      notes=p('notes'), created=dt.datetime.now().isoformat(timespec='seconds'),
                                      git_commit=_git_commit())
            self.poses['kinematics'] = kin
            self.poses['controller_frame'] = self.ctrl
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup(self, child, stamp):
        when = Time() if stamp is None else Time(nanoseconds=int(round(stamp * 1e9)))
        try:
            tf = self.buffer.lookup_transform(self.base, child, when, timeout=Duration(seconds=1.0))
        except TransformException as e:
            raise LookupError(str(e)) from None
        q, t = tf.transform.rotation, tf.transform.translation
        return Sample(t=np.array([t.x, t.y, t.z]), q=np.array([q.x, q.y, q.z, q.w]),
                      stamp=Time.from_msg(tf.header.stamp).nanoseconds * 1e-9)

    def capture(self) -> str:
        try:
            c = capture_pose(self._lookup, self._now, time.sleep, self.flange, self.ctrl, self.limits, self.require_ctrl)
        except Rejected as e:
            return f'rejected: {e}'
        e = add_pose(self.poses, c['R'], c['t'], stamp=c['stamp'], controller=c['controller'])
        save_pose_set(self.path, self.poses)
        extra = ''.join(f'\n  warning: {n}' for n in c['notes'])
        return f"pose {e['id']} saved: t = {np.round(c['t'] * 1e3, 2)} mm ({len(self.poses['poses'])} in {self.path}){extra}"

    def undo(self) -> str:
        if not self.poses['poses']:
            return 'nothing to remove'
        self.poses['poses'].pop()
        save_pose_set(self.path, self.poses)
        return f"last pose removed ({len(self.poses['poses'])} left)"


def main() -> None:
    rclpy.init()
    node = FlangePoseRecorder()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    print('Read-only recorder: this node never moves the robot.\nEnter = record, u = undo, q = quit')
    try:
        while True:
            key = input('> ').strip().lower()
            if key == 'q':
                break
            try:
                print(node.undo() if key == 'u' else node.capture())
            except Exception as e:  # TF errors: report and keep going
                print(f'not recorded: {e}')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        if node.poses['poses']:
            save_pose_set(node.path, node.poses)
        print(f"{len(node.poses['poses'])} poses in {node.path}")
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
