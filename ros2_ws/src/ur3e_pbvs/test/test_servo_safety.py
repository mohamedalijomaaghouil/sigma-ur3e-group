"""Safety logic of the PBVS servo (core/servo_safety.py) and static checks of what the servo / monitor can publish."""
import ast
import math
from pathlib import Path

import numpy as np
import pytest

from ur3e_geometry.transforms import rotvec_to_matrix
from ur3e_pbvs.core.servo_safety import (CollisionWatch, GuardLimits, SessionGuards, command_path_ok, lookahead_states,
                                         make_blend_piece, make_segment, stop_segment)

NODES = Path(__file__).resolve().parents[1] / 'ur3e_pbvs' / 'nodes'


def T(t=(0, 0, 0), rv=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rotvec_to_matrix(np.asarray(rv, float)), t
    return M


def test_segments():
    q, dq = [0.1, -1.0, 1.2, 0.0, 1.5, -9.0], [0.02, 0, -0.01, 0, 0, 0.05]
    pos, vel = make_segment(q, dq, 0.1)
    assert np.allclose(pos, np.array(q) + 0.1 * np.array(dq)) and vel == dq
    pos, vel = stop_segment(q, dq, 0.1)
    assert np.allclose(pos, np.array(q) + 0.05 * np.array(dq)) and vel == [0.0] * 6     # ends at rest
    with pytest.raises(ValueError):
        make_segment(q, [float('nan')] * 6, 0.1)


@pytest.mark.parametrize('kw,expected', [
    (dict(T_bc=T((0.21, 0, 0))), 'camera_travel_limit'),
    (dict(T_bc=T(rv=(0, 0, math.radians(50)))), 'camera_rotation_limit'),
    (dict(dist=0.14), 'too_close_to_marker'),
    (dict(status='ESTOP'), 'estop'),
    (dict(status='SAFETY_LIMIT'), 'safety_limit'),
    (dict(stop='joints_stale'), 'joints_stale'),
    (dict(stop='clock_mismatch'), 'clock_mismatch'),
    (dict(now=61.0), 'session_timeout'),
    (dict(), ''),
])
def test_guards_single(kw, expected):
    g = SessionGuards(GuardLimits(), T(), 0.0)
    assert g.check(kw.get('now', 1.0), kw.get('T_bc', T((0.05, 0, 0))), kw.get('dist', 0.3),
                   kw.get('status', 'TRACKING_PBVS'), kw.get('stop', '')) == expected


def test_guards_lost_and_done():
    g = SessionGuards(GuardLimits(max_lost_s=1.0, aligned_done_s=1.0), T(), 0.0)
    assert g.check(1.0, T(), None, 'WATCHDOG_HOLD', 'target_lost') == ''
    assert g.check(1.9, T(), None, 'WATCHDOG_HOLD', 'target_lost') == ''
    assert g.check(2.1, T(), None, 'WATCHDOG_HOLD', 'target_lost') == 'target_lost'
    g = SessionGuards(GuardLimits(), T(), 0.0)
    assert g.check(1.0, T(), 0.2, 'ALIGNED', '') == ''
    assert g.check(1.5, T(), 0.2, 'TRACKING_PBVS', '') == ''        # leaving ALIGNED resets the timer
    assert g.check(2.0, T(), 0.2, 'ALIGNED', '') == ''
    assert g.check(3.0, T(), 0.2, 'ALIGNED', '') == 'task_done_aligned'


def _publisher_topics(src):
    tree, consts = ast.parse(src), {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign) and isinstance(n.value, ast.Constant) and isinstance(n.value.value, str):
            for t in n.targets:
                if isinstance(t, ast.Name):
                    consts[t.id] = n.value.value
    out = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == 'create_publisher':
            a = n.args[1]
            out.append(consts[a.id] if isinstance(a, ast.Name) else a.value)
    return out


def test_servo_publishes_only_scaled_trajectory_and_status():
    src = (NODES / 'pbvs_servo.py').read_text()
    assert sorted(_publisher_topics(src)) == ['/pbvs/servo/status', '/scaled_joint_trajectory_controller/joint_trajectory']
    for forbidden in ('forward_velocity_controller/commands', 'switch_controller', 'urscript', 'Float64MultiArray',
                      'SwitchController', 'speedj', 'dashboard'):
        assert forbidden not in src, forbidden
    assert 'self.armed, self.session_guards, self.disarm_reason, self.last_dq = False' in src       # starts DISARMED
    assert 'installed_calibration_paths()' in src and "refusing to command the robot with PRELIMINARY" in src


def test_monitor_cannot_command():
    src = (NODES / 'pbvs_monitor.py').read_text()
    assert _publisher_topics(src) == []
    assert "create_client(SetBool, '/pbvs_servo/arm')" in src


OK_STATE = {'scaled_joint_trajectory_controller': 'active', 'forward_velocity_controller': 'inactive'}


@pytest.mark.parametrize('state, age, running, ok, why', [
    (OK_STATE, 0.5, True, True, ''),
    (OK_STATE, 0.5, False, False, 'not running'),                     # paused / stopped on the pendant
    (OK_STATE, 0.5, None, False, 'unknown'),                          # driver silent: fail closed
    (OK_STATE, 3.5, True, False, 'controller states unknown'),
    ({'scaled_joint_trajectory_controller': 'inactive'}, 0.5, True, False, 'is not active'),
    ({**OK_STATE, 'freedrive_mode_controller': 'active'}, 0.5, True, False, 'unexpected active'),
])
def test_command_path(state, age, running, ok, why):
    got_ok, got_why = command_path_ok(state, age, running)
    assert got_ok is ok and why in got_why


def test_servo_rechecks_command_path_while_armed():
    src = (NODES / 'pbvs_servo.py').read_text()
    assert "PROGRAM_TOPIC = '/io_and_status_controller/robot_program_running'" in src
    assert 'durability=DurabilityPolicy.TRANSIENT_LOCAL' in src             # latched publisher in the UR driver
    step = src[src.index('    def step(self):'):src.index('    def publish_status')]
    assert step.index('self.controllers_ok()') < step.index('self.send(')    # checked before every segment
    assert "self.disarm('External Control program stopped/paused')" in src
    assert 'self.log[0].flush()' in src


@pytest.mark.parametrize('node_file', ['pbvs_servo.py', 'pbvs_dry_run.py'])
def test_node_attributes_do_not_shadow_rclpy(node_file):
    """30/11 rehearsal: `self.guards = ...` crashed pbvs_servo at start (rclpy Node.guards is a read-only property)."""
    rclpy_node = pytest.importorskip('rclpy.node')
    reserved = set(dir(rclpy_node.Node))
    tree = ast.parse((NODES / node_file).read_text())
    assigned = {t.attr for n in ast.walk(tree) if isinstance(n, (ast.Assign, ast.AugAssign, ast.AnnAssign))
                for tgt in (n.targets if isinstance(n, ast.Assign) else [n.target])
                for t in (tgt.elts if isinstance(tgt, ast.Tuple) else [tgt])
                if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == 'self'}
    assert not assigned & reserved, assigned & reserved


def test_servo_sets_its_own_signal_handlers():
    """SIGINT may be inherited as ignored (background start); SIGTERM must also send the stop segment."""
    src = (NODES / 'pbvs_servo.py').read_text()
    assert 'signal.signal(signal.SIGINT, _stop)' in src and 'signal.signal(signal.SIGTERM, _stop)' in src
    assert src.index('signal.signal(signal.SIGINT') < src.index('rclpy.init(')


def test_monitor_exit_shuts_the_servo_down():
    launch = (NODES.parents[2] / 'ur3e_bringup' / 'launch' / 'pbvs_servo.launch.py').read_text()
    mon = launch[launch.index("executable='pbvs_monitor'"):]
    assert "on_exit=[Shutdown(" in mon[:300]
    assert 'ExternalShutdownException' in (NODES / 'pbvs_monitor.py').read_text()


def test_step_mode_checks_before_every_step_and_cancels_on_disarm():
    src = (NODES / 'pbvs_servo.py').read_text()
    step = src[src.index('    def step(self):'):src.index('    def publish_status')]
    assert step.index('self.controllers_ok()') < step.index('self.send_step(')
    disarm = src[src.index('    def disarm(self, reason):'):src.index('    def send(self')]
    assert 'cancel_goal_async()' in disarm and 'self.step_token += 1' in disarm
    assert "velocities=[0.0] * 6" in src                     # every step ends at rest
    assert "command_mode='step'" in src



def test_blend_piece_cruises_then_stops():
    q, dq = [0.1, -1.0, 1.2, 0.0, 1.5, -4.0], [0.05, -0.02, 0.0, 0.01, 0.0, -0.07]
    (p1, v1, t1), (p2, v2, t2) = make_blend_piece(q, dq, 0.5, 0.3)
    assert t1 == 0.5 and t2 == pytest.approx(0.8)
    assert np.allclose(v1, dq) and np.allclose(v2, 0.0)                       # ends at rest
    assert np.allclose(np.subtract(p1, q), np.multiply(dq, 0.5))
    assert np.allclose(np.subtract(p2, p1), np.multiply(dq, 0.15))           # linear deceleration: dq * stop / 2
    with pytest.raises(ValueError):
        make_blend_piece(q, [np.nan] * 6, 0.5, 0.3)


def test_blend_mode_checks_before_every_piece():
    src = (NODES / 'pbvs_servo.py').read_text()
    step = src[src.index('    def step(self):'):src.index('    def publish_status')]
    assert step.index('self.controllers_ok()') < step.index('self.send_blend(')
    assert "'blend_stop_s' if self.g('command_mode') == 'blend'" in src     # disarm decelerates to rest



def test_lookahead_states():
    st = lookahead_states([0.0] * 6, [0.1, 0, 0, 0, 0, -0.2], [0.75, 1.5])
    assert [h for h, _ in st] == [0.0, 0.75, 1.5]
    assert np.allclose(st[2][1], [0.15, 0, 0, 0, 0, -0.3])


def test_collision_watch_fails_closed_and_latches():
    w = CollisionWatch(max_age_s=1.0)
    assert w.check(0.0)[0] is False and 'no collision check yet' in w.check(0.0)[1]
    b = w.new_batch(10.0, 3)
    w.on_result(b, 0.0, True); w.on_result(b, 0.75, True)
    assert w.check(10.1)[0] is False                                    # batch incomplete: not OK yet
    w.on_result(b, 1.5, True)
    assert w.check(10.5) == (True, '')
    assert w.check(11.2) == (False, 'collision checker not answering')  # stale
    b = w.new_batch(11.3, 3)
    w.on_result(b, 0.0, True); w.on_result(b, 1.5, False, 'upper_arm_link/ur3e_tool')
    ok, why = w.check(11.4)
    assert not ok and '+1.50 s' in why and 'upper_arm_link/ur3e_tool' in why
    w.on_result(b - 1, 0.0, True)                                       # late answer of an old batch: ignored
    assert not w.check(11.4)[0]
    b = w.new_batch(11.5, 1); w.on_result(b, 0.0, True)                 # later all-valid batch clears the latch
    assert w.check(11.6) == (True, '')


def test_servo_checks_collisions_at_arming_and_while_armed():
    src = (NODES / 'pbvs_servo.py').read_text()
    arm = src[src.index('    def on_arm('):src.index('    def disarm(')]
    assert 'self.collision.check(now)' in arm
    step = src[src.index('    def step(self):'):src.index('    def publish_status')]
    assert step.index('self.collision.check(now)') < step.index('self.send_blend(')
    assert "'/check_state_validity'" in src and "collision_check=True" in src
