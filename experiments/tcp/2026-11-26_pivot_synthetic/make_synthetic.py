"""Generate the synthetic pose sets and config of this experiment (all values synthetic).

    cd ros2_ws/src/ur3e_calibration
    PYTHONPATH=. python3 ../../../experiments/tcp/2026-11-26_pivot_synthetic/make_synthetic.py
    python3 -m ur3e_calibration.scripts.estimate_tcp --config ../../../experiments/tcp/2026-11-26_pivot_synthetic/config.yaml \
        --poses ../../../experiments/tcp/2026-11-26_pivot_synthetic/poses_A.yaml \
        --validation ../../../experiments/tcp/2026-11-26_pivot_synthetic/poses_B.yaml \
        --output-dir ../../../experiments/tcp/2026-11-26_pivot_synthetic
"""
from pathlib import Path

import numpy as np
import yaml

from ur3e_calibration.core.pivot_synthetic import synthetic_pivot_poses
from ur3e_calibration.core.rotations import rotvec_to_matrix
from ur3e_calibration.core.tcp_io import add_pose, new_pose_set, save_pose_set

HERE = Path(__file__).parent
# Synthetic ground truth. NOT our gripper: the real default TCP is read on the pendant.
DEFAULT_TCP_POS = [0.0, 0.0, 0.170]
DEFAULT_TCP_RV = [0.0, 0.0, 0.0]
TRUE_OFFSET = np.array([0.0005, -0.0008, 0.0015])   # true TCP = default + offset (tool0 axes)
POINTER = [0.0, 0.0, 0.010]                          # pointer tip 10 mm beyond the TCP along TCP z
NOISE = dict(sigma_t=1e-4, sigma_r_deg=0.02, sigma_pivot=5e-5)

R_tcp = rotvec_to_matrix(DEFAULT_TCP_RV)
true_tip = np.array(DEFAULT_TCP_POS) + TRUE_OFFSET + R_tcp @ POINTER

for set_id, pivot, seed in (('A', [0.30, -0.20, 0.05], 11), ('B', [0.15, 0.25, 0.02], 12)):
    R, t = synthetic_pivot_poses(true_tip, pivot, n_poses=12, max_tilt_deg=30, max_spin_deg=45, seed=seed, **NOISE)
    ps = new_pose_set(session='2026-11-26_pivot_synthetic', pivot_id=set_id, base_frame='base', flange_frame='tool0',
                      source='synthetic', notes=f'synthetic, noise {NOISE}, seed {seed}')
    for Ri, ti in zip(R, t):
        add_pose(ps, Ri, ti)
    save_pose_set(HERE / f'poses_{set_id}.yaml', ps)

config = {
    'subsystem': 'tcp', 'experiment_id': '2026-11-26_pivot_synthetic', 'date': '2026-11-26',
    'validation_level': 'offline',
    'purpose': 'Software validation of the pivot pipeline on synthetic data with a known TCP offset',
    'default_tcp': {'name': 'Synthetic default TCP', 'source': 'synthetic (not the OnRobot value)',
                    'position_m': DEFAULT_TCP_POS, 'rotation_vector_rad': DEFAULT_TCP_RV},
    'pointer': {'used': True, 'description': 'synthetic pointer', 'tip_in_tcp_m': POINTER},
    'ground_truth': {'true_tcp_minus_default_m': [float(x) for x in TRUE_OFFSET]},
    'noise': NOISE, 'poses_per_set': 12, 'max_tilt_deg': 30, 'max_spin_deg': 45,
}
(HERE / 'config.yaml').write_text(yaml.safe_dump(config, sort_keys=False, default_flow_style=None))
print('wrote', HERE)
