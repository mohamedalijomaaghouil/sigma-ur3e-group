"""End-to-end offline pipeline on synthetic pose files (all values synthetic, not our gripper)."""
import json

import numpy as np
import pytest
import yaml

from ur3e_calibration.core.pivot_synthetic import synthetic_pivot_poses
from ur3e_calibration.core.rotations import rotvec_to_matrix
from ur3e_calibration.core.tcp_io import add_pose, new_pose_set, save_pose_set
from ur3e_calibration.scripts.estimate_tcp import check_controller_fk, estimate

RV_TCP = [0.0, 0.0, np.pi / 2]
T_TCP = np.array([0.0, 0.0, 0.170])
OFFSET = np.array([0.0006, -0.0004, 0.0012])      # true TCP = default + OFFSET (tool0 axes)
POINTER = np.array([0.0, 0.0, 0.010])


def write_set(path, pivot, seed, source='synthetic', controller=True, kinematics='calibrated', ctrl_error=None,
              pivot_id=None):
    tip = T_TCP + OFFSET + rotvec_to_matrix(RV_TCP) @ POINTER
    R, t = synthetic_pivot_poses(tip, pivot, n_poses=12, sigma_t=3e-5, seed=seed)
    ps = new_pose_set(session='test', pivot_id=pivot_id or str(seed), base_frame='base', flange_frame='tool0', source=source)
    if source == 'robot':
        ps['kinematics'] = {'model': kinematics, 'sha256': 'abc' if kinematics == 'calibrated' else ''}
    R_tcp = rotvec_to_matrix(RV_TCP)
    for i, (Ri, ti) in enumerate(zip(R, t)):
        tc = ti + Ri @ T_TCP + (ctrl_error(i) if ctrl_error else 0.0)
        add_pose(ps, Ri, ti, controller=(Ri @ R_tcp, tc) if controller else None)
    save_pose_set(path, ps)
    return R, t


def write_config(path, filled=True):
    cfg = {'default_tcp': {'name': 'synthetic default', 'position_m': [float(x) for x in T_TCP] if filled else [None] * 3,
                           'rotation_vector_rad': RV_TCP if filled else [None] * 3},
           'pointer': {'used': True, 'tip_in_tcp_m': [float(x) for x in POINTER]}}
    path.write_text(yaml.safe_dump(cfg))


def write_named_config(path, active='true_default', pointer_std=(1e-5, 1e-5, 2e-5), other_point='fingertip centre'):
    """Two named references: the synthetic default and one 5 mm further along z."""
    cfg = {'active_tcp': active,
           'reference_tcps': [
               {'name': 'true_default', 'position_m': [float(x) for x in T_TCP], 'rotation_vector_rad': RV_TCP,
                'represents': 'fingertip centre', 'validation_status': 'unknown'},
               {'name': 'other', 'position_m': [0.0, 0.0, 0.175], 'rotation_vector_rad': RV_TCP,
                'represents': other_point, 'validation_status': 'unknown'}],
           'pointer': {'used': True, 'reference_point': 'fingertip centre', 'tip_in_tcp_m': [float(x) for x in POINTER],
                       'tip_in_tcp_std_m': list(pointer_std) if pointer_std else None}}
    path.write_text(yaml.safe_dump(cfg))


def test_pipeline_outputs(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=1)
    write_set(tmp_path / 'B.yaml', [0.2, 0.15, 0.03], seed=2)
    write_config(tmp_path / 'cfg.yaml')
    out = tmp_path / 'run'
    result, metrics = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], out)

    assert np.allclose(result['position_m'], T_TCP + OFFSET, atol=2e-4)
    assert np.allclose(result['comparisons'][0]['delta_tool0_m'], OFFSET, atol=2e-4)
    assert result['status'] == 'candidate' and result['child_frame'] == 'gripper_tcp'
    assert result['controller_tcp']['max_position_deviation_m'] == pytest.approx(0.0, abs=1e-9)

    m = json.loads((out / 'metrics.json').read_text())
    assert m['subsystem'] == 'tcp' and m['validation_level'] == 'offline'
    assert m['data_source'] == 'synthetic' and m['hardware_validation'] == 'not_applicable' and m['checks'] is None
    primary, default, ctrl = m['methods']
    assert primary['role'] == 'primary' and default['role'] == 'reference'
    # On independent poses the pivot estimate stays on the divot better than the (offset) default.
    assert primary['metrics']['validation_spread_rms_mm'] < default['metrics']['validation_spread_rms_mm']
    assert primary['metrics']['repeatability_mm'] < 0.2
    assert default['metrics']['delta_to_pivot_mm'] == pytest.approx(np.linalg.norm(OFFSET) * 1000, abs=0.2)
    assert any('Synthetic' in lim for lim in m['limitations'])
    assert (out / 'tcp_result.yaml').exists() and (out / 'residuals.csv').exists() and (out / 'config.yaml').exists()


def test_pipeline_without_default_tcp(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=3, controller=False)
    write_config(tmp_path / 'cfg.yaml', filled=False)
    result, metrics = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [], tmp_path / 'run')
    assert result['comparisons'] == [] and result['rotation_vector_rad'] is None
    assert len(metrics['methods']) == 1
    assert any('no values' in lim for lim in metrics['limitations'])


def test_refuses_mixed_sources(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=4)
    write_set(tmp_path / 'B.yaml', [0.2, 0.1, 0.05], seed=5, source='robot')
    write_config(tmp_path / 'cfg.yaml')
    with pytest.raises(ValueError, match='mix'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run')


def test_two_named_references_on_same_poses(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=11)
    write_set(tmp_path / 'B.yaml', [0.2, 0.15, 0.03], seed=12)
    write_named_config(tmp_path / 'cfg.yaml')
    result, m = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run')
    by_name = {c['name']: c for c in result['comparisons']}
    assert set(by_name) == {'true_default', 'other'}
    # Same pivoted point predicted by both: the differences are the reference offsets (other = default + 5 mm z).
    assert np.allclose(by_name['true_default']['delta_tool0_m'], OFFSET, atol=2e-4)
    assert np.allclose(by_name['other']['delta_tool0_m'], OFFSET - [0, 0, 0.005], atol=2e-4)
    assert by_name['true_default']['validation_spread_rms_m'] < by_name['other']['validation_spread_rms_m']
    refs = [x for x in m['methods'] if x['role'] == 'reference' and x['name'] in by_name]
    assert all(x['metrics']['delta_over_sigma'] is not None for x in refs)
    assert result['controller_tcp']['active_tcp'] == 'true_default' and result['controller_tcp']['consistent']


def test_reference_for_another_physical_point_is_not_compared(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=13)
    write_named_config(tmp_path / 'cfg.yaml', other_point='finger base')
    result, m = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [], tmp_path / 'run')
    assert [c['name'] for c in result['comparisons']] == ['true_default']
    assert any('other not compared' in lim for lim in m['limitations'])
    # Undeclared physical point (empty `represents`): never compared either.
    write_named_config(tmp_path / 'cfg_empty.yaml', other_point='')
    result, _ = estimate(tmp_path / 'cfg_empty.yaml', tmp_path / 'A.yaml', [], tmp_path / 'run2')
    assert [c['name'] for c in result['comparisons']] == ['true_default']


def test_validation_must_be_independent(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=14)
    write_named_config(tmp_path / 'cfg.yaml')
    with pytest.raises(ValueError, match='used twice'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'A.yaml'], tmp_path / 'run')
    (tmp_path / 'A_copy.yaml').write_text((tmp_path / 'A.yaml').read_text())
    with pytest.raises(ValueError, match='same session and pivot_id'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'A_copy.yaml'], tmp_path / 'run')
    data = yaml.safe_load((tmp_path / 'A.yaml').read_text())
    data['pivot_id'] = 'A2'
    (tmp_path / 'A_copy.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='identical to fit poses'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'A_copy.yaml'], tmp_path / 'run')


def test_robot_data_is_acquired_not_validated(tmp_path):
    # All checks pass: the estimator still only says "pending_review", never "validated".
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=15, source='robot')
    write_set(tmp_path / 'B.yaml', [0.2, 0.15, 0.03], seed=16, source='robot')
    write_named_config(tmp_path / 'cfg.yaml')
    result, m = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run')
    assert m['validation_level'] == 'hardware' and m['data_source'] == 'robot'
    assert all(m['checks'].values()) and m['hardware_validation'] == 'pending_review'
    # Missing pointer uncertainty is enough to fail the checks.
    write_named_config(tmp_path / 'cfg2.yaml', pointer_std=None)
    _, m2 = estimate(tmp_path / 'cfg2.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run2')
    assert not m2['checks']['pointer_uncertainty_given'] and m2['hardware_validation'] == 'checks_failed'


def test_nominal_kinematics_fail_checks_and_mixing_is_refused(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=17, source='robot', kinematics='nominal')
    write_set(tmp_path / 'B.yaml', [0.2, 0.15, 0.03], seed=18, source='robot', kinematics='nominal')
    write_named_config(tmp_path / 'cfg.yaml')
    _, m = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run')
    assert not m['checks']['kinematics_calibrated'] and m['hardware_validation'] == 'checks_failed'
    write_set(tmp_path / 'C.yaml', [0.2, 0.15, 0.03], seed=19, source='robot', kinematics='calibrated')
    with pytest.raises(ValueError, match='kinematic models'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'C.yaml'], tmp_path / 'run')


def test_controller_check_detects_configuration_dependent_error(tmp_path):
    # Controller vs FK error that changes with the pose (as with uncalibrated kinematics): 0 to 2 mm.
    write_set(tmp_path / 'K.yaml', [0.3, -0.2, 0.05], seed=20, source='robot',
              ctrl_error=lambda i: np.array([0.0, 0.0002 * i, 0.0]))
    write_named_config(tmp_path / 'cfg.yaml')
    r = check_controller_fk(tmp_path / 'cfg.yaml', tmp_path / 'K.yaml')
    assert not r['consistent'] and r['max_position_deviation_m'] > 0.001
    write_set(tmp_path / 'K2.yaml', [0.3, -0.2, 0.05], seed=21, source='robot')
    assert check_controller_fk(tmp_path / 'cfg.yaml', tmp_path / 'K2.yaml')['consistent']
    # Wrong active TCP declared: constant offset of 5 mm, not consistent.
    write_named_config(tmp_path / 'cfg_other.yaml', active='other')
    r = check_controller_fk(tmp_path / 'cfg_other.yaml', tmp_path / 'K2.yaml')
    assert not r['consistent'] and r['mean_position_error_m'] == pytest.approx(0.005, abs=1e-6)


def test_partial_controller_poses(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=22)
    data = yaml.safe_load((tmp_path / 'A.yaml').read_text())
    for p in data['poses'][:3]:
        del p['controller_position'], p['controller_quaternion_xyzw']
    (tmp_path / 'A.yaml').write_text(yaml.safe_dump(data))
    write_named_config(tmp_path / 'cfg.yaml')
    result, m = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [], tmp_path / 'run')
    assert result['controller_tcp']['n_poses'] == 9
    assert any('missing for 3' in lim for lim in m['limitations'])
