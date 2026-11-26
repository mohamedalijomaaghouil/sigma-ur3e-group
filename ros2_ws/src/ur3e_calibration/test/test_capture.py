"""Capture rules of the read-only recorder (core/capture.py), with fake TF lookups (no ROS)."""
import numpy as np
import pytest

from ur3e_calibration.core.capture import CaptureLimits, Rejected, Sample, capture_pose
from ur3e_calibration.core.rotations import matrix_to_quat, rotvec_to_matrix

Q = matrix_to_quat(rotvec_to_matrix([0.1, -0.2, 0.3]))
T = np.array([0.3, -0.1, 0.2])
LIM = CaptureLimits(settle_s=0.3)


class FakeTF:
    """Clock + TF: flange samples are served in order; the controller at the requested stamp."""

    def __init__(self, flange, controller=None, now=10.0, controller_lag=0.0, controller_interp=True):
        self.flange, self.controller, self.t = list(flange), controller, now
        self.lag, self.interp, self.requests = controller_lag, controller_interp, []

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt

    def lookup(self, child, stamp):
        self.requests.append((child, stamp))
        if child == 'tool0':
            return self.flange.pop(0)
        if self.controller is None:
            raise LookupError('frame tool0_controller does not exist')
        if stamp is not None and not self.interp:
            raise LookupError('extrapolation into the future')
        return Sample(self.controller[0], self.controller[1], (stamp if stamp is not None else self.t) - self.lag)


def s(t=T, q=Q, stamp=10.0):
    return Sample(np.asarray(t, float), np.asarray(q, float), stamp)


def run(tf, **kw):
    return capture_pose(tf.lookup, tf.now, tf.sleep, 'tool0', kw.pop('controller', 'tool0_controller'), LIM, **kw)


def test_still_robot_with_synchronised_controller():
    tf = FakeTF([s(stamp=10.0), s(stamp=10.29)], controller=(T + [0, 0, 0.15], Q))
    c = run(tf)
    assert np.allclose(c['t'], T) and c['controller'] is not None and not c['notes']
    assert ('tool0_controller', 10.29) in tf.requests          # read at the flange stamp


def test_robot_moved_is_rejected():
    tf = FakeTF([s(stamp=10.0), s(t=T + [0.0005, 0, 0], stamp=10.29)])
    with pytest.raises(Rejected, match='moved'):
        run(tf)


def test_stale_zero_stamp_and_invalid_are_rejected():
    with pytest.raises(Rejected, match='old'):
        run(FakeTF([s(stamp=9.0), s(stamp=9.1)]))
    with pytest.raises(Rejected, match='stamp is zero'):
        run(FakeTF([s(stamp=0.0), s(stamp=0.0)], now=0.1))
    with pytest.raises(Rejected, match='quaternion'):
        run(FakeTF([s(q=[0, 0, 0, 2.0]), s(stamp=10.29)]))
    with pytest.raises(Rejected, match='non-finite'):
        run(FakeTF([s(t=[np.nan, 0, 0]), s(stamp=10.29)]))
    with pytest.raises(Rejected, match='did not update'):
        run(FakeTF([s(stamp=10.0), s(stamp=10.0)]))


def test_optional_controller_unavailable_keeps_pose():
    c = run(FakeTF([s(stamp=10.0), s(stamp=10.29)], controller=None))
    assert c['controller'] is None and 'not recorded' in c['notes'][0]
    with pytest.raises(Rejected, match='required'):
        run(FakeTF([s(stamp=10.0), s(stamp=10.29)], controller=None), require_controller=True)
    c = run(FakeTF([s(stamp=10.0), s(stamp=10.29)]), controller='')     # disabled
    assert c['controller'] is None and not c['notes']


def test_controller_fallback_must_be_synchronised():
    # Interpolation at the flange stamp fails; latest controller sample 5 ms away: accepted.
    tf = FakeTF([s(stamp=10.0), s(stamp=10.295)], controller=(T, Q), controller_interp=False, controller_lag=0.005)
    assert run(tf)['controller'] is not None
    # 100 ms away: not synchronised, pose kept without controller (optional) or rejected (required).
    tf = FakeTF([s(stamp=10.0), s(stamp=10.2)], controller=(T, Q), controller_interp=False)
    c = run(tf)
    assert c['controller'] is None and 'not synchronised' in c['notes'][0]
    tf = FakeTF([s(stamp=10.0), s(stamp=10.2)], controller=(T, Q), controller_interp=False)
    with pytest.raises(Rejected, match='not synchronised'):
        run(tf, require_controller=True)
