"""Record flange poses for pivot calibration (read-only: never commands the robot).

The operator moves the robot by hand (freedrive on the pendant) so that the tool point stays in the
divot, releases it, then presses Enter here. The node reads TF base_frame -> flange_frame (and,
optionally, base_frame -> controller_frame) twice, `settle_s` apart, and keeps the pose only if the
robot did not move in between and TF is fresh. The file is rewritten after every pose.

    ros2 run ur3e_calibration flange_pose_recorder --ros-args \
        -p output_file:=experiments/tcp/<run>/poses_A.yaml -p session:=<run> -p pivot_id:=A -p operator:=<name>

Keys: Enter = record, u = remove the last pose, q = save and quit.
Requires the UR driver (joint_states + robot_state_publisher) to be running.
"""
from __future__ import annotations

import datetime as dt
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
from tf2_ros import Buffer, TransformListener

from ur3e_calibration.core.rotations import quat_to_matrix, rotation_angle
from ur3e_calibration.core.tcp_io import add_pose, load_pose_set, new_pose_set, save_pose_set


def _git_commit() -> str:
    try:
        return subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, check=True).stdout.strip()
    except Exception:
        return ''


def _to_rt(tf):
    q = tf.transform.rotation
    p = tf.transform.translation
    return quat_to_matrix([q.x, q.y, q.z, q.w]), np.array([p.x, p.y, p.z])


class FlangePoseRecorder(Node):
    def __init__(self) -> None:
        super().__init__('flange_pose_recorder')
        d = self.declare_parameter
        d('output_file', '')
        d('append', False)                     # continue an existing file instead of refusing it
        d('base_frame', 'base')                # UR controller base; tool0_controller is a child of it
        d('flange_frame', 'tool0')
        d('controller_frame', 'tool0_controller')  # '' to disable; reports the active pendant TCP
        d('session', '')
        d('pivot_id', 'A')
        d('operator', '')
        d('notes', '')
        d('settle_s', 0.3)
        d('max_motion_m', 0.0002)
        d('max_motion_deg', 0.05)
        d('max_tf_age_s', 0.5)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        if not p('output_file'):
            raise SystemExit('set -p output_file:=<path>.yaml')
        self.path = Path(p('output_file'))
        self.base, self.flange, self.ctrl = p('base_frame'), p('flange_frame'), p('controller_frame')
        self.settle_s, self.max_motion = p('settle_s'), p('max_motion_m')
        self.max_motion_rad, self.max_age = np.radians(p('max_motion_deg')), p('max_tf_age_s')

        if self.path.exists():
            if not p('append'):
                raise SystemExit(f'{self.path} exists; use -p append:=true or another file')
            self.poses = yaml.safe_load(self.path.read_text())
            load_pose_set(self.path)  # validates the format
            if (self.poses['base_frame'], self.poses['flange_frame']) != (self.base, self.flange):
                raise SystemExit('existing file uses other frames')
        else:
            self.poses = new_pose_set(session=p('session'), pivot_id=p('pivot_id'), base_frame=self.base,
                                      flange_frame=self.flange, source='robot', operator=p('operator'),
                                      notes=p('notes'), created=dt.datetime.now().isoformat(timespec='seconds'),
                                      git_commit=_git_commit())
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def _lookup(self, child):
        tf = self.buffer.lookup_transform(self.base, child, Time(), timeout=Duration(seconds=1.0))
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        if age > self.max_age:
            raise RuntimeError(f'TF {self.base}->{child} is {age:.2f} s old (driver running?)')
        return tf

    def capture(self) -> str:
        first = self._lookup(self.flange)
        time.sleep(self.settle_s)
        tf = self._lookup(self.flange)
        R0, t0 = _to_rt(first)
        R, t = _to_rt(tf)
        moved = np.linalg.norm(t - t0)
        turned = rotation_angle(R0.T @ R)
        if moved > self.max_motion or turned > self.max_motion_rad:
            return f'rejected: robot moved {moved * 1e3:.3f} mm / {np.degrees(turned):.3f} deg while recording'
        controller = _to_rt(self._lookup(self.ctrl)) if self.ctrl else None
        stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        e = add_pose(self.poses, R, t, stamp=stamp, controller=controller)
        save_pose_set(self.path, self.poses)
        return f"pose {e['id']} saved: t = {np.round(t * 1e3, 2)} mm ({len(self.poses['poses'])} in {self.path})"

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
