"""End-to-end offline pipeline on synthetic pose files (all values synthetic)."""
import json

import numpy as np
import pytest
import yaml

from ur3e_calibration.core.pivot_synthetic import synthetic_pivot_poses
from ur3e_calibration.core.rotations import rotvec_to_matrix
from ur3e_calibration.core.tcp_io import add_pose, new_pose_set, save_pose_set
from ur3e_calibration.scripts.estimate_tcp import estimate

RV_TCP = [0.0, 0.0, np.pi / 2]
T_TCP = np.array([0.0, 0.0, 0.170])
OFFSET = np.array([0.0006, -0.0004, 0.0012])      # true TCP = default + OFFSET (tool0 axes)
POINTER = np.array([0.0, 0.0, 0.010])


def write_set(path, pivot, seed, source='synthetic', controller=True):
    tip = T_TCP + OFFSET + rotvec_to_matrix(RV_TCP) @ POINTER
    R, t = synthetic_pivot_poses(tip, pivot, n_poses=12, sigma_t=3e-5, seed=seed)
    ps = new_pose_set(session='test', pivot_id=str(seed), base_frame='base', flange_frame='tool0', source=source)
    R_tcp = rotvec_to_matrix(RV_TCP)
    for Ri, ti in zip(R, t):
        add_pose(ps, Ri, ti, controller=(Ri @ R_tcp, ti + Ri @ T_TCP) if controller else None)
    save_pose_set(path, ps)


def write_config(path, filled=True):
    cfg = {'default_tcp': {'name': 'synthetic default', 'position_m': [float(x) for x in T_TCP] if filled else [None] * 3,
                           'rotation_vector_rad': RV_TCP if filled else [None] * 3},
           'pointer': {'used': True, 'tip_in_tcp_m': [float(x) for x in POINTER]}}
    path.write_text(yaml.safe_dump(cfg))


def test_pipeline_outputs(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=1)
    write_set(tmp_path / 'B.yaml', [0.2, 0.15, 0.03], seed=2)
    write_config(tmp_path / 'cfg.yaml')
    out = tmp_path / 'run'
    result, metrics = estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], out)

    assert np.allclose(result['position_m'], T_TCP + OFFSET, atol=2e-4)
    assert np.allclose(result['comparison']['delta_tool0_m'], OFFSET, atol=2e-4)
    assert result['status'] == 'candidate' and result['child_frame'] == 'gripper_tcp'
    assert result['controller_tcp']['position_vs_default_m'] == pytest.approx(0.0, abs=1e-9)

    m = json.loads((out / 'metrics.json').read_text())
    assert m['subsystem'] == 'tcp' and m['validation_level'] == 'offline'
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
    assert result['comparison'] is None and result['rotation_vector_rad'] is None
    assert len(metrics['methods']) == 1
    assert any('not filled' in lim for lim in metrics['limitations'])


def test_refuses_mixed_sources(tmp_path):
    write_set(tmp_path / 'A.yaml', [0.3, -0.2, 0.05], seed=4)
    write_set(tmp_path / 'B.yaml', [0.2, 0.1, 0.05], seed=5, source='robot')
    write_config(tmp_path / 'cfg.yaml')
    with pytest.raises(ValueError, match='mix'):
        estimate(tmp_path / 'cfg.yaml', tmp_path / 'A.yaml', [tmp_path / 'B.yaml'], tmp_path / 'run')
