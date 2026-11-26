"""Files of the TCP calibration: flange pose sets, reference TCP configuration, result YAML.

Formats: docs/TCP_CALIBRATION.md, section 6. SI units; quaternions x, y, z, w; UR pendant
orientations as rotation vectors (rad).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml

from ur3e_calibration.core.rotations import matrix_to_quat, quat_to_matrix, rotvec_to_matrix

POSES_KIND = 'flange_poses'


def _floats(v):
    return [float(x) for x in np.asarray(v, dtype=float).ravel()]


# ------------------------------------------------------------------ flange pose sets

def new_pose_set(*, session: str, pivot_id: str, base_frame: str, flange_frame: str, source: str,
                 operator: str = '', notes: str = '', created: str = '', git_commit: str = '') -> dict:
    """source: 'robot' (recorded on the UR3e) or 'synthetic'."""
    if source not in ('robot', 'synthetic'):
        raise ValueError("source must be 'robot' or 'synthetic'")
    return {'schema_version': 1, 'kind': POSES_KIND, 'source': source, 'session': session,
            'pivot_id': pivot_id, 'base_frame': base_frame, 'flange_frame': flange_frame,
            'created': created, 'operator': operator, 'git_commit': git_commit, 'notes': notes,
            'poses': []}


def add_pose(pose_set: dict, R, t, stamp: float = 0.0, controller=None) -> dict:
    """Append T_base_flange = (R, t). controller: optional (R, t) of the controller TCP frame
    (tool0_controller) in the same base frame, recorded at the same time."""
    entry = {'id': len(pose_set['poses']), 'stamp': float(stamp),
             'position': _floats(t), 'quaternion_xyzw': _floats(matrix_to_quat(R))}
    if controller is not None:
        entry['controller_position'] = _floats(controller[1])
        entry['controller_quaternion_xyzw'] = _floats(matrix_to_quat(controller[0]))
    pose_set['poses'].append(entry)
    return entry


def save_pose_set(path, pose_set: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(yaml.safe_dump(pose_set, sort_keys=False, default_flow_style=None))
    tmp.replace(path)


def load_pose_set(path):
    """Returns (meta dict, R (n, 3, 3), t (n, 3), controller or None).
    controller = (R (n, 3, 3), t (n, 3)) when every pose has a controller entry."""
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or data.get('kind') != POSES_KIND:
        raise ValueError(f'{path}: not a {POSES_KIND} file')
    poses = data.get('poses') or []
    R = np.array([quat_to_matrix(p['quaternion_xyzw']) for p in poses]).reshape(-1, 3, 3)
    t = np.array([p['position'] for p in poses], dtype=float).reshape(-1, 3)
    controller = None
    if poses and all('controller_position' in p for p in poses):
        controller = (np.array([quat_to_matrix(p['controller_quaternion_xyzw']) for p in poses]),
                      np.array([p['controller_position'] for p in poses], dtype=float))
    meta = {k: v for k, v in data.items() if k != 'poses'}
    return meta, R, t, controller


# ------------------------------------------------------------------ reference TCP configuration

def load_config(path) -> dict:
    return yaml.safe_load(Path(path).read_text()) or {}


def reference_tcp(config: dict):
    """(R_tool0_tcp, t_tool0_tcp) of the default (OnRobot) TCP, or None if not filled in yet."""
    ref = config.get('default_tcp') or {}
    pos, rv = ref.get('position_m'), ref.get('rotation_vector_rad')
    if pos is None or rv is None or any(v is None for v in list(pos) + list(rv)):
        return None
    return rotvec_to_matrix(rv), np.asarray(pos, dtype=float)


def pointer_offset(config: dict) -> np.ndarray:
    """Pivoted point expressed in the default TCP frame (m). Zero when no pointer is used."""
    p = config.get('pointer') or {}
    if not p.get('used', False):
        return np.zeros(3)
    off = p.get('tip_in_tcp_m')
    if off is None or any(v is None for v in off):
        raise ValueError('pointer.used is true but pointer.tip_in_tcp_m is not filled in')
    return np.asarray(off, dtype=float)


def save_yaml(path, data: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False, default_flow_style=None))
