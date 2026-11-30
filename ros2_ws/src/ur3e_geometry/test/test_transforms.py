import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from ur3e_geometry import transforms as tf  # noqa: E402

RNG = np.random.default_rng(0)


def random_R():
    return tf.rotvec_to_matrix(RNG.normal(size=3))


def test_quat_roundtrip_and_sign():
    for _ in range(200):
        R = random_R()
        q = tf.matrix_to_quat(R)
        assert q[3] >= 0 and np.isclose(np.linalg.norm(q), 1)
        assert np.allclose(tf.quat_to_matrix(q), R, atol=1e-12)
        assert np.allclose(tf.quat_to_matrix(-q), R, atol=1e-12)


def test_quat_order_is_xyzw():
    R = tf.rotvec_to_matrix([0, 0, np.pi / 2])        # 90° about z
    assert np.allclose(tf.matrix_to_quat(R), [0, 0, np.sqrt(0.5), np.sqrt(0.5)])


def test_rotvec_roundtrip_including_near_pi():
    for theta in [0.0, 1e-9, 0.3, 2.0, np.pi - 1e-6]:
        u = RNG.normal(size=3)
        u /= np.linalg.norm(u)
        R = tf.rotvec_to_matrix(theta * u)
        assert np.isclose(tf.rotation_angle(R), theta, atol=1e-8)
        assert np.allclose(tf.rotvec_to_matrix(tf.matrix_to_rotvec(R)), R, atol=1e-8)


def test_angle_between_is_symmetric_metric():
    A, B = random_R(), random_R()
    assert np.isclose(tf.angle_between(A, B), tf.angle_between(B, A))
    assert np.isclose(tf.angle_between(A, A), 0, atol=1e-7)


def test_inverse_and_composition():
    T = tf.make_transform(random_R(), RNG.normal(size=3))
    assert np.allclose(T @ tf.invert_transform(T), np.eye(4), atol=1e-12)
    P = RNG.normal(size=(5, 3))
    assert np.allclose(tf.transform_points(tf.invert_transform(T), tf.transform_points(T, P)), P)


def test_tq_roundtrip():
    T = tf.make_transform(random_R(), [0.1, -0.2, 0.3])
    t, q = tf.transform_to_tq(T)
    assert np.allclose(tf.tq_to_transform(t, q), T)


def test_is_rotation_matrix():
    assert tf.is_rotation_matrix(random_R())
    assert not tf.is_rotation_matrix(np.diag([1, 1, -1.0]))
    assert not tf.is_rotation_matrix(np.full((3, 3), np.nan))


def test_average_rotations_recovers_mean_and_ignores_quaternion_sign():
    R0 = random_R()
    Rs = [R0 @ tf.rotvec_to_matrix(RNG.normal(0, 0.01, 3)) for _ in range(500)]
    assert np.degrees(tf.angle_between(tf.average_rotations(Rs), R0)) < 0.1
    # symmetric pair around R0: mean is exactly R0
    d = tf.rotvec_to_matrix([0.2, 0, 0])
    assert tf.angle_between(tf.average_rotations([R0 @ d, R0 @ d.T]), R0) < 1e-9


def test_average_transforms_spread():
    T0 = tf.make_transform(random_R(), [0, 0, 0.3])
    Ts = [tf.make_transform(T0[:3, :3] @ tf.rotvec_to_matrix(RNG.normal(0, 0.002, 3)),
                            T0[:3, 3] + RNG.normal(0, 0.001, 3)) for _ in range(2000)]
    Tm, tstd, rrms = tf.average_transforms(Ts)
    assert np.allclose(Tm[:3, 3], T0[:3, 3], atol=1e-4)
    assert np.allclose(tstd, 0.001, rtol=0.1)
    assert np.isclose(rrms, 0.002 * np.sqrt(3), rtol=0.1)


def test_errors():
    with pytest.raises(ValueError):
        tf.quat_to_matrix([0, 0, 0, 0])
    with pytest.raises(ValueError):
        tf.average_rotations([])
