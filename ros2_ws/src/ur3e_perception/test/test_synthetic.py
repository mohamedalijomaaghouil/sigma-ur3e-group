import numpy as np
import pytest

from ur3e_perception.core import synthetic as S


def test_facing_pose_orientation():
    T = S.facing_pose(0, 0, 1.0)
    # marker z points to the camera, marker y up in the image (−y of the camera)
    assert np.allclose(T[:3, 2], [0, 0, -1]) and np.allclose(T[:3, 1], [0, -1, 0])
    assert np.isclose(np.linalg.det(T[:3, :3]), 1.0)


def test_projection_behind_camera_raises():
    with pytest.raises(ValueError):
        S.project(np.eye(3), S.facing_pose(0, 0, -1.0), np.zeros((1, 3)))


def test_degradations_are_deterministic_and_bounded():
    img = np.tile(np.arange(256, dtype=np.uint8), (8, 1))
    a = S.add_noise(img, 10, np.random.default_rng(1))
    b = S.add_noise(img, 10, np.random.default_rng(1))
    assert np.array_equal(a, b)
    assert S.scale_intensity(img, 2.0).max() == 255
    assert S.contrast(img, 0.0).std() == 0
    assert S.motion_blur(img, 1.0).tolist() == img.tolist()
    blurred = S.motion_blur(np.pad(np.full((5, 5), 255, np.uint8), 10), 7.0)
    assert blurred.sum() == pytest.approx(255 * 25, rel=0.02)   # kernel preserves energy


def test_occluder_regions():
    c = S.corner_occluder(0.1, 0.2, corner=0)
    assert np.allclose(c.mean(0), [-0.05, 0.05])
    assert np.allclose(np.ptp(c, axis=0), [0.02, 0.02])
    assert np.allclose(np.ptp(S.band_occluder(0.1, 0.3), axis=0)[0], 0.03)
