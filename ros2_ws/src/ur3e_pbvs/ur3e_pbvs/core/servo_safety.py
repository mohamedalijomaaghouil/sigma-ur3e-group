"""Pure safety logic of the PBVS servo node (unit-tested, no ROS).

Command path: every control step sends ONE short trajectory segment to scaled_joint_trajectory_controller:
the point q + dq·h reached at time h (h = 0.1 s), with velocity dq. A new segment replaces the previous one.
If the node stops sending, the last segment ends at most h later and the robot stops by itself; the pendant
speed slider scales the segments (scaled JTC). Disarming sends a final segment that ends at rest.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ur3e_geometry.transforms import angle_between


def make_segment(q: Sequence[float], dq: Sequence[float], horizon_s: float) -> Tuple[List[float], List[float]]:
    """Point reached after horizon_s at constant velocity dq, with that velocity (streaming segment)."""
    q, dq = np.asarray(q, float), np.asarray(dq, float)
    if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq))) or horizon_s <= 0:
        raise ValueError('invalid segment input')
    return list(q + dq * horizon_s), list(dq)


def stop_segment(q: Sequence[float], dq: Sequence[float], horizon_s: float) -> Tuple[List[float], List[float]]:
    """Final segment: decelerate linearly to rest over horizon_s (distance dq·h/2), end velocity 0."""
    q, dq = np.asarray(q, float), np.asarray(dq, float)
    return list(q + dq * horizon_s / 2.0), [0.0] * len(q)


def make_blend_piece(q: Sequence[float], dq: Sequence[float], cruise_s: float, stop_s: float) -> List[Tuple[List[float], List[float], float]]:
    """Blend piece (command_mode 'blend'): cruise at dq until cruise_s, then decelerate linearly to rest over stop_s.

    Sent every blend period (< cruise_s), so while the node runs the robot never reaches the stop part; if the node
    stops, the robot ends the cruise and comes to rest by itself. Points: (positions, velocities, time_from_start).
    """
    q, dq = np.asarray(q, float), np.asarray(dq, float)
    if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq))) or cruise_s <= 0 or stop_s <= 0:
        raise ValueError('invalid blend piece input')
    p1 = q + dq * cruise_s
    p2 = p1 + dq * stop_s / 2.0
    return [(list(p1), list(dq), cruise_s), (list(p2), [0.0] * len(q), cruise_s + stop_s)]


def lookahead_states(q: Sequence[float], dq: Sequence[float], horizons_s: Sequence[float]) -> List[Tuple[float, List[float]]]:
    """[(t, q + dq·t)] for t = 0 and each horizon: the joint states the collision checker is asked about."""
    q, dq = np.asarray(q, float), np.asarray(dq, float)
    return [(0.0, list(q))] + [(float(t), list(q + dq * float(t))) for t in horizons_s]


class CollisionWatch:
    """Result of the periodic self-collision checks (MoveIt /check_state_validity).

    A batch = the current state + its look-ahead states. OK only if the last COMPLETE batch was all valid and is
    recent (max_age_s); a predicted collision is latched until a later batch is all valid. Fails closed.
    """

    def __init__(self, max_age_s: float):
        self.max_age_s = float(max_age_s)
        self.ok_t: Optional[float] = None
        self.bad = ''
        self._batch, self._expect, self._results, self._t = 0, 0, [], 0.0

    def new_batch(self, t: float, n: int) -> int:
        self._batch, self._expect, self._results, self._t = self._batch + 1, n, [], float(t)
        return self._batch

    def on_result(self, batch: int, horizon_s: float, valid: bool, contacts: str = '') -> None:
        if batch != self._batch:
            return                                            # answer to an older batch
        self._results.append((horizon_s, valid, contacts))
        if not valid:
            self.bad = f'collision predicted at +{horizon_s:.2f} s: {contacts or "unknown bodies"}'
        if len(self._results) == self._expect and all(v for _, v, _ in self._results):
            self.ok_t, self.bad = self._t, ''

    def check(self, now: float) -> Tuple[bool, str]:
        if self.bad:
            return False, self.bad
        if self.ok_t is None:
            return False, 'no collision check yet (run_collision_model.sh running?)'
        if float(now) - self.ok_t > self.max_age_s:
            return False, 'collision checker not answering'
        return True, ''


REQUIRED_ACTIVE = 'scaled_joint_trajectory_controller'
FORBIDDEN_ACTIVE = ('forward_velocity_controller', 'forward_position_controller', 'joint_trajectory_controller',
                    'passthrough_trajectory_controller', 'force_mode_controller', 'freedrive_mode_controller')
MAX_CONTROLLER_STATE_AGE_S = 3.0


def command_path_ok(ctrl_state: dict, ctrl_state_age_s: float, program_running: Optional[bool]) -> Tuple[bool, str]:
    """Can trajectory segments reach the robot as intended? Checked at arming AND at every armed step.

    Fails closed: unknown program state or stale controller list = not ok. A paused/stopped External Control
    program must disarm, otherwise pressing play again would resume the servo without re-arming.
    """
    if program_running is not True:
        return False, ('External Control program not running' if program_running is False
                       else 'robot_program_running unknown (UR driver not publishing?)')
    if ctrl_state_age_s > MAX_CONTROLLER_STATE_AGE_S:
        return False, 'controller states unknown (controller_manager not answering)'
    if ctrl_state.get(REQUIRED_ACTIVE) != 'active':
        return False, f'{REQUIRED_ACTIVE} is not active'
    bad = [n for n in FORBIDDEN_ACTIVE if ctrl_state.get(n) == 'active']
    return (False, f'unexpected active controller(s): {bad}') if bad else (True, '')


@dataclass
class GuardLimits:
    min_marker_distance_m: float = 0.15        # camera never closer than this to the marker
    max_camera_travel_m: float = 0.20          # from the camera position at arming
    max_camera_rotation_deg: float = 45.0      # from the camera orientation at arming
    max_session_s: float = 60.0                # armed time
    max_lost_s: float = 1.0                    # target lost (after the controlled stop) -> disarm
    aligned_done_s: float = 1.0                # ALIGNED continuously this long -> task done, disarm


class SessionGuards:
    """Checks one armed session. check() returns '' or the reason to disarm."""

    def __init__(self, limits: GuardLimits, T_base_cam0: np.ndarray, t0: float):
        self.L, self.T0, self.t0 = limits, np.asarray(T_base_cam0, float), float(t0)
        self.lost_since: Optional[float] = None
        self.aligned_since: Optional[float] = None

    def check(self, now: float, T_base_cam: Optional[np.ndarray], marker_distance_m: Optional[float],
              status: str, stop_reason: str) -> str:
        if now - self.t0 > self.L.max_session_s:
            return 'session_timeout'
        if stop_reason in ('joints_stale', 'clock_mismatch'):
            return stop_reason
        if status in ('ESTOP', 'SAFETY_LIMIT'):
            return status.lower()
        if T_base_cam is not None:
            if np.linalg.norm(T_base_cam[:3, 3] - self.T0[:3, 3]) > self.L.max_camera_travel_m:
                return 'camera_travel_limit'
            if math.degrees(angle_between(T_base_cam[:3, :3], self.T0[:3, :3])) > self.L.max_camera_rotation_deg:
                return 'camera_rotation_limit'
        if marker_distance_m is not None and marker_distance_m < self.L.min_marker_distance_m:
            return 'too_close_to_marker'
        if status == 'WATCHDOG_HOLD':
            self.lost_since = now if self.lost_since is None else self.lost_since
            if now - self.lost_since > self.L.max_lost_s:
                return 'target_lost'
        else:
            self.lost_since = None
        if status == 'ALIGNED':
            self.aligned_since = now if self.aligned_since is None else self.aligned_since
            if now - self.aligned_since >= self.L.aligned_done_s:
                return 'task_done_aligned'
        else:
            self.aligned_since = None
        return ''
