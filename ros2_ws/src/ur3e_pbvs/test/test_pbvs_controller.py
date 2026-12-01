"""Tests of the imported controller (ur3e_pbvs.core.object_servo_controller) with the corrections C1-C6,
the coupled PBVS variant and the perception adapter.

The first two tests are PORTED from the teammate's test_ur3e_vision.py (origin/b0-b6-ur3e-jazzy-suite @ 7dec497,
TestAutoArucoAndObjectVisualServoing). Adaptation: every target carries timestamp = controller time, because
[C2] now rejects stamps from another clock (the original used time.time() stamps with now = 1.0 / 10.0).
"""
import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

import ur3e_control.core.ur3e_kinematics as K
from ur3e_geometry.transforms import angle_between, rotvec_to_matrix
from ur3e_pbvs.core.adapter import MeasurementBuffer, desired_depth_from_pose, target_from_pose
from ur3e_pbvs.core.object_servo_controller import (R_DESIRED_CAM_MARKER, ObjectTarget,
                                                     UR3eObjectVisualServoController)

Q_REF = list(np.radians([-90.0, -112.0, -68.0, -90.0, 90.0, 0.0]))
KMAT = np.array([[603.84, 0, 333.57], [0, 603.90, 248.46], [0, 0, 1]])


@pytest.fixture(scope='module', autouse=True)
def calibration():
    K.load_calibration(*K.preliminary_calibration_paths())


def stamped(target, t):
    return dataclasses.replace(target, timestamp=t)


# ---------------------------------------------------------------- ported (teammate) tests
def test_ported_object_servo_modes():
    q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]
    target_offset = ObjectTarget(source="aruco", label="ArUco #582", center_px=(420.0, 180.0),
                                 pos_cam_m=(0.07, -0.04, 0.45), orientation_deg=15.0)
    target_aligned = ObjectTarget(source="aruco", label="ArUco #582", center_px=(320.5, 240.5),
                                  pos_cam_m=(0.0, 0.0, 0.35), orientation_deg=0.5)
    for mode, expected in [("IBVS", "TRACKING_IBVS"), ("PBVS", "TRACKING_PBVS"), ("HYBRID_25D", "TRACKING_HYBRID")]:
        ctrl = UR3eObjectVisualServoController(mode=mode, gain=0.85, desired_z_m=0.35, max_joint_speed_deg_s=15.0)
        t = 1.0
        for _ in range(15):
            res = ctrl.compute_step(q_obs, stamped(target_offset, t), now=t)
            t += 0.01
        assert res.status == expected
        assert any(abs(v) > 1e-3 for v in res.joint_velocities_rad_s)
        assert max(abs(s) for s in res.joint_speeds_deg_s) <= 15.05
        for _ in range(40):
            res_al = ctrl.compute_step(q_obs, stamped(target_aligned, t), now=t)
            t += 0.01
        assert res_al.status == "ALIGNED"
        assert max(abs(v) for v in res_al.joint_velocities_rad_s) == pytest.approx(0.0, abs=1e-4)


def test_ported_watchdog_and_estop():
    q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]
    target = ObjectTarget(source="shape", label="Circle Blue", center_px=(450.0, 300.0), pos_cam_m=(0.09, 0.04, 0.42))
    ctrl = UR3eObjectVisualServoController(mode="HYBRID_25D", watchdog_timeout_s=0.25)
    t = 10.0
    for _ in range(10):
        ctrl.compute_step(q_obs, stamped(target, t), now=t)
        t += 0.01
    res_lost = ctrl.compute_step(q_obs, None, now=t + 0.40)
    assert res_lost.status == "WATCHDOG_HOLD" and res_lost.joint_velocities_rad_s == [0.0] * 6
    ctrl.emergency_stop()
    res_estop = ctrl.compute_step(q_obs, stamped(target, t + 0.45), now=t + 0.45)
    assert res_estop.status == "ESTOP" and res_estop.joint_velocities_rad_s == [0.0] * 6


# ---------------------------------------------------------------- helpers
def pose(t_mm, R=R_DESIRED_CAM_MARKER):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(t_mm, float) / 1e3
    return T


def rot(axis, deg):
    return rotvec_to_matrix(np.asarray(axis, float) / np.linalg.norm(axis) * math.radians(deg))


def ctrl_pbvs(**kw):
    args = dict(mode='PBVS', gain=0.8, desired_z_m=0.20, control_depth=True, control_yaw=True)
    args.update(kw)
    return UR3eObjectVisualServoController(**args)


def move_camera(T_cam_marker, twist, dt):
    """Marker pose after the camera moved with twist (v, ω) expressed in the camera frame for dt."""
    D = np.eye(4)
    D[:3, :3] = rotvec_to_matrix(np.asarray(twist[3:]) * dt)
    D[:3, 3] = np.asarray(twist[:3]) * dt
    return np.linalg.inv(D) @ T_cam_marker


def pose_error(T):
    return 1e3 * np.linalg.norm(T[:3, 3] - [0, 0, 0.20]), math.degrees(angle_between(T[:3, :3], R_DESIRED_CAM_MARKER))


# ---------------------------------------------------------------- signs / convergence direction
@pytest.mark.parametrize('coupling', [False, True])
@pytest.mark.parametrize('t_mm,R,check', [
    ((40, 0, 200), R_DESIRED_CAM_MARKER, lambda tw: tw[0] > 0),     # marker right -> camera moves +x
    ((0, -30, 200), R_DESIRED_CAM_MARKER, lambda tw: tw[1] < 0),    # marker up -> camera moves -y
    ((0, 0, 280), R_DESIRED_CAM_MARKER, lambda tw: tw[2] > 0),      # marker too far -> camera moves forward
    ((0, 0, 200), rot([0, 0, 1], 20) @ R_DESIRED_CAM_MARKER, lambda tw: tw[5] > 0),   # yaw +20 -> rotate +z
])
def test_twist_signs(coupling, t_mm, R, check):
    c = ctrl_pbvs(pbvs_coupling=coupling)
    res = c.compute_step(Q_REF, target_from_pose(pose(t_mm, R), 1.0, KMAT), now=1.0)
    assert check(res.camera_twist), res.camera_twist


@pytest.mark.parametrize('coupling', [False, True])
@pytest.mark.parametrize('t_mm,R', [
    ((40, -30, 280), R_DESIRED_CAM_MARKER),                          # translation
    ((0, 0, 200), rot([1, 0, 0], 12) @ R_DESIRED_CAM_MARKER),        # pure tilt about x
    ((0, 0, 200), rot([0, 1, 0], -12) @ R_DESIRED_CAM_MARKER),       # pure tilt about y
    ((0, 0, 200), rot([0, 0, 1], 30) @ R_DESIRED_CAM_MARKER),        # pure yaw
    ((30, 20, 250), rot([1, 1, 0.5], 15) @ R_DESIRED_CAM_MARKER),    # combined
])
def test_camera_twist_converges_to_desired_pose(coupling, t_mm, R):
    """Apply the commanded camera twist (camera-frame kinematics, no robot) for up to 10 s: the controller
    reaches ALIGNED with the pose inside the tolerances. (The original law first drifts sideways on a pure
    tilt, up to ~15 mm, then recovers: compared in the synthetic study, not asserted here.)"""
    c = ctrl_pbvs(pbvs_coupling=coupling)
    T, now = pose(t_mm, R), 0.0
    for _ in range(1000):
        res = c.compute_step(Q_REF, target_from_pose(T, now, KMAT), now=now)
        if res.status == 'ALIGNED':
            break
        T = move_camera(T, res.camera_twist, 0.01)
        now += 0.01
    e_t, e_r = pose_error(T)
    assert res.status == 'ALIGNED', (res.status, e_t, e_r)
    assert e_t <= 1e3 * math.hypot(c.deadband_xy_m, c.deadband_z_m) + 0.1
    assert e_r <= c.deadband_tilt_deg + c.deadband_yaw_deg + 0.1


# ---------------------------------------------------------------- [C1] convergence criteria
@pytest.mark.parametrize('R', [rot([1, 0, 0], 10) @ R_DESIRED_CAM_MARKER, rot([0, 1, 0], 10) @ R_DESIRED_CAM_MARKER,
                               rot([0, 0, 1], 10) @ R_DESIRED_CAM_MARKER])
def test_centred_but_misoriented_is_not_aligned(R):
    """Marker centred at exactly 200 mm, orientation wrong: must NOT report ALIGNED."""
    res = ctrl_pbvs().compute_step(Q_REF, target_from_pose(pose((0, 0, 200), R), 1.0, KMAT), now=1.0)
    assert res.status != 'ALIGNED'


def test_original_criterion_missed_tilt():
    """Documents the bug fixed by [C1]: with the tilt test disabled (= original criterion) a 10 deg tilt passes."""
    T = pose((0, 0, 200), rot([1, 0, 0], 10) @ R_DESIRED_CAM_MARKER)
    res = ctrl_pbvs(deadband_tilt_deg=180.0, deadband_xy_m=1.0).compute_step(Q_REF, target_from_pose(T, 1.0, KMAT), now=1.0)
    assert res.status == 'ALIGNED' and res.error_tilt_deg == pytest.approx(10.0, abs=0.1)


def test_desired_pose_is_aligned():
    c = ctrl_pbvs()
    T = pose((1, -1, 201), rot([1, 1, 0], 0.5) @ R_DESIRED_CAM_MARKER)
    assert c.compute_step(Q_REF, target_from_pose(T, 1.0, KMAT), now=1.0).status == 'ALIGNED'


# ---------------------------------------------------------------- [C2] [C3] freshness, clocks
def test_stale_target_and_clock_mismatch():
    T = pose((40, 0, 250))
    res = ctrl_pbvs().compute_step(Q_REF, target_from_pose(T, 1.0 - 0.2, KMAT), now=1.0)
    assert res.status.startswith('WATCHDOG') and res.stop_reason == 'target_stale'
    res = ctrl_pbvs().compute_step(Q_REF, target_from_pose(T, 1.5, KMAT), now=1.0)          # future stamp
    assert res.stop_reason == 'clock_mismatch'
    res = ctrl_pbvs().compute_step(Q_REF, target_from_pose(T, 1.0, KMAT), now=1.0, joint_stamp=0.9)
    assert res.stop_reason == 'joints_stale'
    res = ctrl_pbvs().compute_step(Q_REF, target_from_pose(T, 0.97, KMAT), now=1.0, joint_stamp=0.998)
    assert res.status == 'TRACKING_PBVS'


# ---------------------------------------------------------------- [C4] stopping
def test_controlled_stop_respects_acceleration_limit():
    c = ctrl_pbvs(max_joint_speed_deg_s=12.0, max_joint_accel_deg_s2=25.0)
    T, now = pose((80, -60, 320)), 0.0
    for _ in range(150):                                    # reach cruise speed
        res = c.compute_step(Q_REF, target_from_pose(T, now, KMAT), now=now)
        now += 0.01
    v0 = max(abs(v) for v in res.joint_speeds_deg_s)
    assert v0 > 5.0
    speeds, statuses = [v0], []
    for _ in range(100):                                    # target lost
        r = c.compute_step(Q_REF, None, now=now)
        speeds.append(max(abs(v) for v in r.joint_speeds_deg_s))
        statuses.append(r.status)
        now += 0.01
    dv = -np.diff(speeds)
    assert dv.max() <= 25.0 * 0.01 + 1e-9                   # never faster than the acceleration limit (no jump)
    t_stop = 0.01 * (statuses.index('WATCHDOG_HOLD') + 1)
    assert t_stop <= v0 / 25.0 + 0.02                       # stops within v / a_max
    assert all(s == 'WATCHDOG_DECEL' for s in statuses[:statuses.index('WATCHDOG_HOLD')])


def test_emergency_stop_is_immediate():
    c = ctrl_pbvs()
    T = pose((80, -60, 320))
    for k in range(50):
        c.compute_step(Q_REF, target_from_pose(T, 0.01 * k, KMAT), now=0.01 * k)
    c.emergency_stop()
    r = c.compute_step(Q_REF, target_from_pose(T, 0.5, KMAT), now=0.5)
    assert r.status == 'ESTOP' and r.joint_velocities_rad_s == [0.0] * 6
    assert c.compute_step([float('nan')] * 6, None, now=0.51).status == 'ESTOP'


# ---------------------------------------------------------------- adapter
def test_buffer_invalid_status_drops_pose_immediately():
    b = MeasurementBuffer()
    b.on_pose(pose((0, 0, 200)), 1.00)
    assert b.latest()[0] is not None
    b.on_status(False, 1.0167, 'target_not_found')          # next image invalid
    assert b.latest() == (None, None) and b.last_reason == 'target_not_found'
    b.on_pose(pose((0, 0, 200)), 1.00)                      # late, older pose: ignored
    assert b.latest()[0] is None
    b.on_pose(pose((0, 0, 200)), 1.0333)                    # newer valid pose: accepted
    assert b.latest()[1] == pytest.approx(1.0333)
    b.on_status(True, 1.0333)
    assert b.latest()[0] is not None


def test_desired_pose_check():
    assert desired_depth_from_pose(pose((0, 0, 200))) == pytest.approx(0.20)
    with pytest.raises(ValueError):
        desired_depth_from_pose(pose((10, 0, 200)))
    with pytest.raises(ValueError):
        desired_depth_from_pose(pose((0, 0, 200), rot([0, 0, 1], 5) @ R_DESIRED_CAM_MARKER))


def test_target_from_pose_projection():
    tg = target_from_pose(pose((0, 0, 200)), 2.0, KMAT)
    assert tg.center_px == pytest.approx((333.57, 248.46)) and tg.orientation_deg == pytest.approx(0.0)
    assert tg.timestamp == 2.0 and len(tg.corners_px) == 4


# ---------------------------------------------------------------- [C7] hysteresis
def test_aligned_hysteresis():
    c = ctrl_pbvs(deadband_xy_m=0.002, realign_factor=2.0)
    assert c.compute_step(Q_REF, target_from_pose(pose((1, 0, 200)), 0.0, KMAT), now=0.0).status == 'ALIGNED'
    # 3 mm: above the entry tolerance but below 2x -> stays ALIGNED (no start/stop chatter from noise)
    assert c.compute_step(Q_REF, target_from_pose(pose((3, 0, 200)), 0.01, KMAT), now=0.01).status == 'ALIGNED'
    # 5 mm: above 2x -> tracking again
    assert c.compute_step(Q_REF, target_from_pose(pose((5, 0, 200)), 0.02, KMAT), now=0.02).status == 'TRACKING_PBVS'
    # strict tolerance again until re-aligned
    assert c.compute_step(Q_REF, target_from_pose(pose((3, 0, 200)), 0.03, KMAT), now=0.03).status == 'TRACKING_PBVS'
    c1 = ctrl_pbvs(deadband_xy_m=0.002, realign_factor=1.0)                 # original behaviour
    c1.compute_step(Q_REF, target_from_pose(pose((1, 0, 200)), 0.0, KMAT), now=0.0)
    assert c1.compute_step(Q_REF, target_from_pose(pose((3, 0, 200)), 0.01, KMAT), now=0.01).status == 'TRACKING_PBVS'


# ---------------------------------------------------------------- [C8] joint limits
def _ur_description_limits():
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('ur_description')) / 'config' / 'ur3e' / 'joint_limits.yaml'
    yaml.SafeLoader.add_constructor('!degrees', lambda loader, node: float(loader.construct_scalar(node)))
    return yaml.safe_load(path.read_text())['joint_limits']


def test_limits_within_ur_description_and_j6_unlimited():
    from ur3e_pbvs.core.object_servo_controller import SERVO_JOINT_LIMITS_DEG
    try:
        lim = _ur_description_limits()
    except Exception as exc:          # pragma: no cover
        pytest.skip(f'ur_description not available: {exc}')
    for name, ours in zip(K.UR3E_JOINT_NAMES, SERVO_JOINT_LIMITS_DEG):
        ref = lim[name]
        if not ref.get('has_position_limits', True):
            assert ours is None, name                     # unlimited joint (wrist 3) -> no limit
        else:
            assert ours is not None and ref['min_position'] <= ours[0] and ours[1] <= ref['max_position'], name


def test_j6_beyond_350_deg_is_not_blocked():
    q = list(np.radians([-78.3, -66.8, -86.4, 245.3, 91.6, -530.9]))      # recorded robot pose (30/11/2026)
    c = ctrl_pbvs()
    T = pose((0, 0, 200), rot([0, 0, 1], 25) @ R_DESIRED_CAM_MARKER)      # needs a J6 rotation
    res = None
    for k in range(50):
        res = c.compute_step(q, target_from_pose(T, 0.01 * k, KMAT), now=0.01 * k)
    assert res.status == 'TRACKING_PBVS' and abs(res.joint_speeds_deg_s[5]) > 0.5
