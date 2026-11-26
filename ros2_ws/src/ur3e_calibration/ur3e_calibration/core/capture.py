"""One read-only pose capture for the pivot recorder, independent of ROS (tested with fake lookups).

The node passes `lookup(child, stamp)` that reads TF base -> child at `stamp` (None = latest) and
returns a Sample, or raises LookupError. Rules:
- the flange pose is read twice, `settle_s` apart: rejected if the robot moved in between;
- every sample must be fresh (age <= max_age_s), finite, with a unit quaternion;
- the controller pose (tool0_controller) is read at the stamp of the kept flange sample, so both
  describe the same instant (TF interpolates). If that fails, the latest controller sample is
  accepted only if it is within max_sync_s of the flange stamp;
- the controller frame is optional: if it is unavailable the pose is kept without it, unless
  require_controller is set.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ur3e_calibration.core.rotations import quat_to_matrix, rotation_angle
from ur3e_calibration.core.tcp_io import check_measurement


class Rejected(Exception):
    """The pose must not be recorded (the reason is the message)."""


@dataclass
class Sample:
    t: np.ndarray            # (3,) m
    q: np.ndarray            # (4,) x, y, z, w
    stamp: float             # s

    @property
    def R(self) -> np.ndarray:
        return quat_to_matrix(self.q)


@dataclass
class CaptureLimits:
    settle_s: float = 0.3
    max_motion_m: float = 2e-4
    max_motion_deg: float = 0.05
    max_age_s: float = 0.5
    max_sync_s: float = 0.02


def _check(sample: Sample, now: float, limits: CaptureLimits, what: str) -> Sample:
    try:
        check_measurement(sample.t, sample.q, what)
    except ValueError as e:
        raise Rejected(str(e)) from None
    if sample.stamp <= 0.0:
        raise Rejected(f'{what}: TF stamp is zero (static or invalid transform)')
    age = now - sample.stamp
    if age > limits.max_age_s:
        raise Rejected(f'{what}: TF is {age:.2f} s old (driver running?)')
    return sample


def capture_pose(lookup, now, sleep, flange: str, controller: str = '', limits: CaptureLimits = CaptureLimits(),
                 require_controller: bool = False) -> dict:
    """Returns {'R', 't', 'stamp', 'controller': (R, t) or None, 'notes': [...]} or raises Rejected."""
    try:
        first = _check(lookup(flange, None), now(), limits, flange)
        sleep(limits.settle_s)
        second = _check(lookup(flange, None), now(), limits, flange)
    except LookupError as e:
        raise Rejected(f'{flange} unavailable: {e}') from None
    moved = float(np.linalg.norm(second.t - first.t))
    turned = float(np.degrees(rotation_angle(first.R.T @ second.R)))
    if moved > limits.max_motion_m or turned > limits.max_motion_deg:
        raise Rejected(f'robot moved {moved * 1e3:.3f} mm / {turned:.3f} deg while recording')
    if second.stamp == first.stamp:
        raise Rejected(f'{flange}: TF did not update during {limits.settle_s} s (joint states stalled?)')

    notes, ctrl = [], None
    if controller:
        try:
            try:
                c = lookup(controller, second.stamp)          # same instant as the flange sample
            except LookupError:
                c = lookup(controller, None)
                if abs(c.stamp - second.stamp) > limits.max_sync_s:
                    raise Rejected(f'{controller} is {abs(c.stamp - second.stamp) * 1e3:.0f} ms away from {flange}: not synchronised')
            c = _check(c, now(), limits, controller)
            ctrl = (c.R, c.t)
        except (LookupError, Rejected) as e:
            if require_controller:
                raise Rejected(f'{controller} required but not usable: {e}') from None
            notes.append(f'{controller} not recorded for this pose: {e}')
    return {'R': second.R, 't': second.t, 'stamp': second.stamp, 'controller': ctrl, 'notes': notes}
