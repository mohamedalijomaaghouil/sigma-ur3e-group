"""Verification of the imported UR3e kinematics (ur3e_control.core.ur3e_kinematics).

1. Explicit calibration loading (C5): nothing is computed before load_calibration, missing files raise.
2. FK base_link -> tool0 against the official ur_description (Humble) chain, generated with xacro from the
   SAME kinematics file (independent reference: the URDF joint tree parsed with urdf_parser_py).
3. Geometric Jacobian (tool0, base_link) and camera Jacobian (camera optical frame) against finite differences.
"""
import os
import shutil
import subprocess

import numpy as np
import pytest

import ur3e_control.core.ur3e_kinematics as K

KIN, HE = K.preliminary_calibration_paths()
RNG = np.random.default_rng(3)
Q_TEST = [np.radians([-90, -112, -68, -90, 90, 0])] + [RNG.uniform(-np.pi, np.pi, 6) for _ in range(8)]


@pytest.fixture(scope='module', autouse=True)
def calibration():
    return K.load_calibration(KIN, HE)


def test_no_implicit_fallback(tmp_path):
    assert not hasattr(K, '_FALLBACK_URDF_KINEMATICS') and not hasattr(K, '_FALLBACK_HANDEYE_QUAT')
    with pytest.raises(FileNotFoundError):
        K.load_ur3e_kinematics_calibration(str(tmp_path / 'missing.yaml'))
    with pytest.raises(FileNotFoundError):
        K.load_handeye_calibration(str(tmp_path / 'missing.calib'))
    bad = tmp_path / 'bad.yaml'
    bad.write_text('kinematics: {shoulder: {x: 0}}\n')
    with pytest.raises(ValueError):
        K.load_ur3e_kinematics_calibration(str(bad))


def test_sources_are_reported(calibration):
    assert calibration['kinematics'].endswith('preliminary/my_ur3e_calibration.yaml')
    assert calibration['handeye'].endswith('preliminary/ur3e_d435.calib')


def test_handeye_values_as_documented():
    R, t = K.R_TOOL0_CAM_CALIB, K.T_TOOL0_CAM_CALIB
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
    assert np.allclose(1e3 * t, [70.36, -37.86, 30.92], atol=0.01)
    assert np.degrees(np.arctan2(R[1, 0], R[0, 0])) == pytest.approx(87.9, abs=0.1)   # ~88 deg about tool0 z
    assert R[2, 2] > 0.999                                                            # optical axis ~ tool0 z


def _rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def _urdf_fk(robot, q, root='base_link', tip='tool0'):
    names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
    qd = dict(zip(names, q))
    T = np.eye(4)
    for jname in robot.get_chain(root, tip, links=False):
        j = robot.joint_map[jname]
        o = np.eye(4)
        o[:3, :3] = K.rpy_to_rot_matrix(*(j.origin.rpy if j.origin and j.origin.rpy else (0, 0, 0)))
        o[:3, 3] = j.origin.xyz if j.origin and j.origin.xyz else (0, 0, 0)
        T = T @ o
        if j.type in ('revolute', 'continuous'):
            r = np.eye(4)
            r[:3, :3] = _rot(j.axis, qd[jname])
            T = T @ r
    return T


@pytest.fixture(scope='module')
def urdf_robot(tmp_path_factory):
    if shutil.which('xacro') is None:
        pytest.skip('xacro not available (source ROS 2)')
    try:
        from ament_index_python.packages import get_package_share_directory
        from urdf_parser_py.urdf import URDF
        share = get_package_share_directory('ur_description')
    except Exception as exc:
        pytest.skip(f'ur_description / urdf_parser_py not available: {exc}')
    out = tmp_path_factory.mktemp('urdf') / 'ur3e.urdf'
    subprocess.run(['xacro', os.path.join(share, 'urdf', 'ur.urdf.xacro'), 'ur_type:=ur3e', 'name:=ur',
                    f'kinematics_params:={KIN}', '-o', str(out)], check=True, capture_output=True)
    return URDF.from_xml_string(out.read_text())


@pytest.mark.parametrize('q', Q_TEST)
def test_fk_matches_ur_description(urdf_robot, q):
    p, R, _, _ = K.compute_ur3e_fk_base_link(list(q))
    T_ref = _urdf_fk(urdf_robot, q)
    assert np.linalg.norm(p - T_ref[:3, 3]) < 1e-9                 # metres
    assert np.abs(R - T_ref[:3, :3]).max() < 1e-9


def _vee(S):
    return np.array([S[2, 1] - S[1, 2], S[0, 2] - S[2, 0], S[1, 0] - S[0, 1]]) / 2


@pytest.mark.parametrize('q', Q_TEST)
def test_tool0_jacobian_finite_differences(q):
    _, R0, J = K.compute_ur3e_fk_and_jacobian(list(q))
    p0, _, _, _ = K.compute_ur3e_fk_base_link(list(q))
    eps = 1e-7
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        p1, R1, _, _ = K.compute_ur3e_fk_base_link(list(q + dq))
        assert np.allclose((p1 - p0) / eps, J[:3, i], atol=1e-5)
        assert np.allclose(_vee((R1 - R0) @ R0.T / eps), J[3:, i], atol=1e-5)   # omega in base_link


@pytest.mark.parametrize('q', Q_TEST)
def test_camera_jacobian_finite_differences(q):
    """J_cam maps dq to the twist of the camera optical frame ORIGIN, expressed IN the camera frame
    (conventions.md): v = R_base_camᵀ d(p_cam)/dt, [ω]x = R_base_camᵀ dR_base_cam/dt."""
    p0, R0, J = K.compute_ur3e_camera_jacobian(list(q))
    eps = 1e-7
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        p1, R1, _ = K.compute_ur3e_camera_jacobian(list(q + dq))
        assert np.allclose(R0.T @ (p1 - p0) / eps, J[:3, i], atol=1e-5)
        assert np.allclose(_vee(R0.T @ (R1 - R0) / eps), J[3:, i], atol=1e-5)


def test_camera_pose_is_fk_times_handeye():
    q = Q_TEST[0]
    p, R, _, _ = K.compute_ur3e_fk_base_link(list(q))
    pc, Rc, _ = K.compute_ur3e_camera_jacobian(list(q))
    assert np.allclose(pc, p + R @ K.T_TOOL0_CAM_CALIB) and np.allclose(Rc, R @ K.R_TOOL0_CAM_CALIB)


def test_installed_calibration_loads_and_is_ours():
    import yaml
    kin, he = K.installed_calibration_paths()
    data = yaml.safe_load(open(kin))
    assert data['kinematics']['hash'] == 'calib_3520686144007998162'        # our robot (ur_calibration, 30/11/2026)
    R, t = K.load_handeye_calibration(he)
    assert np.allclose(1e3 * t, [-28.34, 65.63, 20.11], atol=0.01)
    assert np.degrees(np.arccos(min(1.0, R[2, 2]))) < 1.0                     # optical axis ~ tool z
    K.load_calibration(kin, he)
    try:
        p, _, _, _ = K.compute_ur3e_fk_base_link(list(Q_TEST[0]))
        assert np.all(np.isfinite(p))
    finally:
        K.load_calibration(KIN, HE)                                           # restore for the other tests
