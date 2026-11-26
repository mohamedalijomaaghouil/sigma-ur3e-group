import numpy as np
import pytest

from ur3e_calibration.core.rotations import (matrix_to_quat, matrix_to_rotvec, quat_to_matrix, rotation_angle,
                                             rotvec_to_matrix)
from ur3e_calibration.core.tcp_io import (add_pose, load_pose_set, new_pose_set, pointer_offset, reference_tcp,
                                          save_pose_set)


def random_rotvecs(n=50, seed=0):
    rng = np.random.default_rng(seed)
    axes = rng.normal(size=(n, 3))
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    return axes * rng.uniform(0, np.pi - 1e-3, size=(n, 1))


def test_rotvec_matrix_roundtrip():
    for rv in random_rotvecs():
        R = rotvec_to_matrix(rv)
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12) and np.linalg.det(R) == pytest.approx(1.0)
        assert np.allclose(matrix_to_rotvec(R), rv, atol=1e-9)
        assert rotation_angle(R) == pytest.approx(np.linalg.norm(rv), abs=1e-7)


def test_quaternion_roundtrip_and_order():
    for rv in random_rotvecs(seed=1):
        R = rotvec_to_matrix(rv)
        q = matrix_to_quat(R)
        assert q[3] >= 0 and np.linalg.norm(q) == pytest.approx(1.0)
        assert np.allclose(quat_to_matrix(q), R, atol=1e-12)
    # x, y, z, w order: 90 deg about z
    q = matrix_to_quat(rotvec_to_matrix([0, 0, np.pi / 2]))
    assert np.allclose(q, [0, 0, np.sqrt(0.5), np.sqrt(0.5)])


def test_small_rotvec():
    assert np.allclose(rotvec_to_matrix([0, 0, 0]), np.eye(3))
    assert np.allclose(matrix_to_rotvec(rotvec_to_matrix([1e-9, 0, 0])), [1e-9, 0, 0], atol=1e-15)


def test_pose_set_roundtrip(tmp_path):
    ps = new_pose_set(session='s', pivot_id='A', base_frame='base', flange_frame='tool0', source='synthetic')
    Rs = [rotvec_to_matrix(rv) for rv in random_rotvecs(4, seed=2)]
    ts = np.arange(12.0).reshape(4, 3) / 10
    for R, t in zip(Rs, ts):
        add_pose(ps, R, t, controller=(R, t + 0.1))
    save_pose_set(tmp_path / 'p.yaml', ps)
    meta, R, t, ctrl = load_pose_set(tmp_path / 'p.yaml')
    assert meta['base_frame'] == 'base' and meta['source'] == 'synthetic'
    assert np.allclose(R, Rs) and np.allclose(t, ts)
    assert np.allclose(ctrl[1], ts + 0.1)


def test_pose_set_rejects_bad_source_and_kind(tmp_path):
    with pytest.raises(ValueError):
        new_pose_set(session='', pivot_id='', base_frame='base', flange_frame='tool0', source='guess')
    (tmp_path / 'x.yaml').write_text('kind: other\n')
    with pytest.raises(ValueError):
        load_pose_set(tmp_path / 'x.yaml')


def test_reference_tcp_and_pointer():
    assert reference_tcp({'default_tcp': {'position_m': [None, None, None], 'rotation_vector_rad': [0, 0, 0]}}) is None
    R, t = reference_tcp({'default_tcp': {'position_m': [0, 0, 0.1], 'rotation_vector_rad': [0, 0, 0]}})
    assert np.allclose(R, np.eye(3)) and np.allclose(t, [0, 0, 0.1])
    assert np.allclose(pointer_offset({'pointer': {'used': False, 'tip_in_tcp_m': [None] * 3}}), 0)
    assert np.allclose(pointer_offset({'pointer': {'used': True, 'tip_in_tcp_m': [0, 0, 0.02]}}), [0, 0, 0.02])
    with pytest.raises(ValueError):
        pointer_offset({'pointer': {'used': True, 'tip_in_tcp_m': [None] * 3}})
