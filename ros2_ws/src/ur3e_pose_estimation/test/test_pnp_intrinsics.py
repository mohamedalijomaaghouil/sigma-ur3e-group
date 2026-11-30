import numpy as np
import pytest
from helpers import CAM, MODEL, corners_for, pnp_camera

from ur3e_camera.core.camera_info_io import CameraIntrinsics
from ur3e_geometry.transforms import angle_between
from ur3e_perception.core import synthetic as S
from ur3e_pose_estimation.core import pnp
from ur3e_pose_estimation.core.intrinsics import CalibrationError, camera_for_pnp, compatibility_reasons
from ur3e_pose_estimation.core.marker_model import MarkerModel

D_SYN = np.array([-0.12, 0.08, 0.001, -0.0005, -0.02])   # synthetic distortion


def test_marker_side_must_be_set():
    for bad in (0.0, -1.0, float('nan')):
        with pytest.raises(ValueError, match='marker side'):
            MarkerModel(bad)


def test_object_points_match_aruco_corner_convention():
    P = MODEL.object_points
    assert np.allclose(P[0], [-0.025, 0.025, 0]) and np.allclose(P[2], [0.025, -0.025, 0])
    # same order as the synthetic renderer's ground truth corners (which match OpenCV ArUco)
    assert np.allclose(P, S.marker_corners_3d(0.05))


@pytest.mark.parametrize('method', ['ippe_square', 'ippe_square_lm', 'iterative'])
@pytest.mark.parametrize('D', [None, D_SYN])
def test_exact_recovery_on_noise_free_corners(method, D):
    T = S.facing_pose(0.02, -0.01, 0.3, tilt_x=0.5, tilt_y=-0.3, inplane=1.0)
    sols = pnp.solve(method, corners_for(T, D), CAM.K, np.zeros(5) if D is None else D, MODEL)
    best = sols[0]
    assert np.allclose(best.t, T[:3, 3], atol=1e-6)
    assert angle_between(best.R, T[:3, :3]) < 1e-6
    assert best.rms_px < 1e-6


def test_ippe_returns_two_solutions_sorted():
    T = S.facing_pose(0.0, 0.0, 0.4, tilt_x=0.3)
    sols = pnp.solve('ippe_square', corners_for(T, noise=0.2), CAM.K, np.zeros(5), MODEL)
    assert len(sols) == 2 and sols[0].rms_px <= sols[1].rms_px
    assert np.degrees(angle_between(sols[0].R, sols[1].R)) > 5


def test_distortion_must_be_applied_exactly_once():
    T = S.facing_pose(0.05, 0.03, 0.3, tilt_x=0.4)
    raw = corners_for(T, D_SYN)
    good = pnp.solve('ippe_square', raw, CAM.K, D_SYN, MODEL)[0]
    ignored = pnp.solve('ippe_square', raw, CAM.K, np.zeros(5), MODEL)[0]        # forgot D
    import cv2
    und = cv2.undistortPoints(raw.reshape(-1, 1, 2), CAM.K, D_SYN, P=CAM.K).reshape(4, 2)
    twice = pnp.solve('ippe_square', und, CAM.K, D_SYN, MODEL)[0]               # corrected twice
    once = pnp.solve('ippe_square', und, CAM.K, np.zeros(5), MODEL)[0]          # undistorted points, D = 0
    err = lambda s: np.linalg.norm(s.t - T[:3, 3])  # noqa: E731
    assert err(good) < 1e-6 and err(once) < 1e-6
    assert err(ignored) > 1e-4 and err(twice) > 1e-4


def test_unknown_method():
    with pytest.raises(ValueError):
        pnp.solve('epnp', np.zeros((4, 2)), CAM.K, np.zeros(5), MODEL)


def test_raw_vs_rectified_camera():
    P = np.hstack([CAM.K * [[0.9], [0.9], [1]], np.zeros((3, 1))])
    intr = CameraIntrinsics(640, 480, CAM.K, D_SYN, P=P)
    raw = camera_for_pnp(intr, 'cam', 'test', image_is_rectified=False)
    rect = camera_for_pnp(intr, 'cam', 'test', image_is_rectified=True)
    assert np.allclose(raw.K, CAM.K) and np.allclose(raw.D, D_SYN)
    assert np.allclose(rect.K, P[:, :3]) and np.allclose(rect.D, 0)


def test_unsupported_distortion_model():
    intr = CameraIntrinsics(640, 480, CAM.K, [0.1, 0.01, 0.0, 0.0], distortion_model='equidistant')
    with pytest.raises(CalibrationError):
        camera_for_pnp(intr, 'cam', 'test', False)


def test_compatibility_reasons():
    cam = pnp_camera()
    assert compatibility_reasons(cam, 640, 480, cam.frame_id) == []
    assert compatibility_reasons(None, 640, 480, 'x') == ['calibration_missing']
    assert 'calibration_size_mismatch' in compatibility_reasons(cam, 960, 540, cam.frame_id)
    assert 'calibration_frame_mismatch' in compatibility_reasons(cam, 640, 480, 'other_frame')


def test_lm_refinement_reaches_lower_reprojection_error():
    rng = np.random.default_rng(2)
    better = 0
    for k in range(30):
        T = S.facing_pose(0.01, 0.0, 0.35, tilt_x=rng.normal(0, 0.03), tilt_y=rng.normal(0, 0.03))  # near face-on
        c = corners_for(T, noise=0.15, rng=rng)
        a = pnp.solve('ippe_square', c, CAM.K, np.zeros(5), MODEL)[0]
        b = pnp.solve('ippe_square_lm', c, CAM.K, np.zeros(5), MODEL)[0]
        assert b.rms_px <= a.rms_px + 1e-9
        better += b.rms_px < 0.9 * a.rms_px
    assert better > 10
