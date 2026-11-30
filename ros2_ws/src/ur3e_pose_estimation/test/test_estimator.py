import numpy as np
import pytest
from helpers import MODEL, corners_for, pnp_camera, target_state

from ur3e_geometry.transforms import angle_between
from ur3e_perception.core import synthetic as S
from ur3e_perception.core.detection import TargetMonitor
from ur3e_pose_estimation.core import validity as V
from ur3e_pose_estimation.core.estimator import MarkerPoseEstimator

T0 = S.facing_pose(0.01, 0.0, 0.3, tilt_x=0.4, tilt_y=0.2, inplane=0.3)


def est(**kw):
    return MarkerPoseEstimator(MODEL, 'ippe_square', V.PoseCheckConfig(**kw))


def run(e, T, stamp, cam=None, now=None, score=1.0, monitor=None, n=1, size=(640, 480), corners=None):
    c = corners_for(T) if corners is None and T is not None else corners
    st = target_state(c, stamp, score, monitor, n)
    return e.estimate(st, size, 'camera_color_optical_frame', cam if cam is not None else pnp_camera(), now)


def test_valid_pose_and_outputs():
    r = run(est(), T0, 1.0, now=1.02)
    assert r.valid and not r.reasons
    assert np.allclose(r.T_cam_marker, T0, atol=1e-6)
    assert np.allclose(r.T_marker_cam @ r.T_cam_marker, np.eye(4), atol=1e-9)
    assert np.isclose(np.linalg.norm(r.quat_xyzw), 1) and r.image_age_s == pytest.approx(0.02)
    assert r.min_depth_m > 0.25 and r.marker_side_px > 50


def test_never_returns_old_pose_when_target_missing():
    e = est()
    assert run(e, T0, 1.0).valid
    r = run(e, None, 1.033)
    assert not r.valid and r.T_cam_marker is None and r.candidate is None and 'target_not_found' in r.reasons


def test_duplicate_target():
    r = run(est(), T0, 1.0, n=2)
    assert not r.valid and 'duplicate_target' in r.reasons


def test_stale_and_out_of_order():
    e = est(max_image_age_s=0.1)
    assert 'stale_image' in run(e, T0, 1.0, now=1.5).reasons
    assert run(e, T0, 2.0, now=2.01).valid
    assert 'non_increasing_stamp' in run(e, T0, 2.0, now=2.02).reasons
    assert 'non_increasing_stamp' in run(e, T0, 1.9, now=2.02).reasons


def test_calibration_problems():
    e = est()
    st = target_state(corners_for(T0), 1.0)
    assert 'calibration_missing' in e.estimate(st, (640, 480), 'camera_color_optical_frame', None).reasons
    assert 'calibration_size_mismatch' in run(est(), T0, 1.0, size=(960, 540)).reasons


def test_small_and_degenerate_markers():
    far = S.facing_pose(0, 0, 2.5)
    assert 'marker_too_small' in run(est(), far, 1.0).reasons
    flat = np.array([[100, 100], [200, 100], [300, 101], [150, 102.0]])
    r = run(est(), None, 1.0, corners=flat)
    assert not r.valid and any(x.startswith('quad_') for x in r.reasons)


def test_behind_camera_and_reprojection():
    assert V.depth_reasons(type('S', (), {'T_cam_marker': S.facing_pose(0, 0, 0.005)})(),
                           MODEL.object_points, V.PoseCheckConfig()) == ['corner_behind_or_too_close']
    rng = np.random.default_rng(3)
    c = corners_for(T0) + rng.normal(0, 3.0, (4, 2))
    r = run(est(), None, 1.0, corners=c)
    assert not r.valid and ('reprojection_rms_high' in r.reasons or 'reprojection_corner_high' in r.reasons)


def test_low_edge_support_rejected_even_with_perfect_reprojection():
    r = run(est(), T0, 1.0, score=0.5)
    assert not r.valid and r.reasons == ('edge_support_low',) and r.candidate.rms_px < 1e-6


def test_discontinuity_rejected_then_relock():
    e = est(relock_frames=3, max_linear_speed_mps=0.5, jump_margin_m=0.01)
    assert run(e, T0, 1.0).valid
    T1 = T0.copy()
    T1[0, 3] += 0.10                     # 10 cm jump in 33 ms
    r1 = run(e, T1, 1.033)
    assert not r1.valid and 'pose_discontinuity' in r1.reasons and r1.T_cam_marker is None
    assert not run(e, T1, 1.066).valid
    r3 = run(e, T1, 1.100)
    assert r3.valid and 'relocked_after_jump' in r3.warnings


def test_history_expires_after_loss():
    e = est(history_timeout_s=0.3)
    assert run(e, T0, 1.0).valid
    T1 = T0.copy()
    T1[0, 3] += 0.10
    r = run(e, T1, 2.0)                  # 1 s later: no history, accepted as fresh
    assert r.valid and 'history_reset' in r.warnings


def test_ambiguity_flagged_without_history_and_resolved_with_it():
    rng = np.random.default_rng(7)
    Tf = S.facing_pose(0.0, 0.0, 1.0, tilt_x=0.15)            # far, nearly face-on, ~30 px: ambiguous
    cfg = dict(min_side_px=10, ambiguity_ratio=3.0, ambiguity_abs_px=0.5, ambiguity_tolerance_deg=0.0)
    flagged = resolved = 0
    for k in range(40):
        e = est(**cfg)
        c = corners_for(Tf, noise=0.3, rng=rng)
        r = e.estimate(target_state(c, 1.0), (640, 480), 'camera_color_optical_frame', pnp_camera())
        if r.ambiguity.ambiguous:
            flagged += 1
            assert not r.valid and 'pose_ambiguous' in r.reasons
            e2 = est(**cfg)
            e2._last_valid = (Tf.copy(), 0.99)                    # true pose known from history
            r2 = e2.estimate(target_state(c, 1.0), (640, 480), 'camera_color_optical_frame', pnp_camera())
            if r2.valid:
                assert r2.chosen_by == 'history'
                assert np.degrees(angle_between(r2.T_cam_marker[:3, :3], Tf[:3, :3])) < \
                    np.degrees(angle_between(r2.alternative.R, Tf[:3, :3]))
                resolved += 1
    assert flagged > 5 and resolved > 0


def test_recovery_flag_passes_through():
    m = TargetMonitor('aruco_marker', 0)
    e = est()
    run(e, T0, 1.0, monitor=m)
    run(e, None, 1.03, monitor=m)
    r = run(e, T0, 1.06, monitor=m)
    assert r.valid and r.recovered


def test_bounded_ambiguity_accepted_with_warning():
    rng = np.random.default_rng(11)
    Tf = S.facing_pose(0.0, 0.0, 0.3, tilt_x=0.04)                # nearly face-on: candidates a few degrees apart
    seen = 0
    for k in range(30):
        e = est(ambiguity_ratio=3.0, ambiguity_abs_px=0.5, ambiguity_tolerance_deg=15.0)
        r = e.estimate(target_state(corners_for(Tf, noise=0.3, rng=rng), 1.0), (640, 480),
                       'camera_color_optical_frame', pnp_camera())
        if r.ambiguity.ambiguous and r.ambiguity.angle_deg <= 15.0:
            seen += 1
            assert r.valid and 'ambiguity_within_tolerance' in r.warnings
            assert np.degrees(angle_between(r.T_cam_marker[:3, :3], Tf[:3, :3])) <= r.ambiguity.angle_deg + 1.0
    assert seen > 5
