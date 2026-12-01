"""Safety logic of the PBVS servo (core/servo_safety.py) and static checks of what the servo / monitor can publish."""
import ast
import math
from pathlib import Path

import numpy as np
import pytest

from ur3e_geometry.transforms import rotvec_to_matrix
from ur3e_pbvs.core.servo_safety import GuardLimits, SessionGuards, make_segment, stop_segment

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
    assert 'self.armed, self.guards, self.disarm_reason, self.last_dq = False' in src       # starts DISARMED
    assert 'installed_calibration_paths()' in src and "refusing to command the robot with PRELIMINARY" in src


def test_monitor_cannot_command():
    src = (NODES / 'pbvs_monitor.py').read_text()
    assert _publisher_topics(src) == []
    assert "create_client(SetBool, '/pbvs_servo/arm')" in src
