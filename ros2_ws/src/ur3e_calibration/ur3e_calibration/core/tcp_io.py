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
# The pendant TCP is relative to the tool flange = tool0 (ur_description). tool0_controller already
# contains the active pendant TCP: using it as the flange would apply the TCP offset twice.
FORBIDDEN_FLANGE_FRAMES = ('tool0_controller',)
MAX_POSITION_M = 2.0            # a UR3e flange is never this far from base: reject garbage
QUAT_NORM_TOL = 1e-3


def _floats(v):
    return [float(x) for x in np.asarray(v, dtype=float).ravel()]


# ------------------------------------------------------------------ flange pose sets

def new_pose_set(*, session: str, pivot_id: str, base_frame: str, flange_frame: str, source: str,
                 operator: str = '', notes: str = '', created: str = '', git_commit: str = '') -> dict:
    """source: 'robot' (recorded on the UR3e) or 'synthetic'."""
    if source not in ('robot', 'synthetic'):
        raise ValueError("source must be 'robot' or 'synthetic'")
    check_flange_frame(flange_frame)
    return {'schema_version': 1, 'kind': POSES_KIND, 'source': source, 'session': session,
            'pivot_id': pivot_id, 'base_frame': base_frame, 'flange_frame': flange_frame,
            'created': created, 'operator': operator, 'git_commit': git_commit, 'notes': notes,
            'poses': []}


def check_flange_frame(flange_frame: str) -> None:
    if flange_frame.split('/')[-1] in FORBIDDEN_FLANGE_FRAMES:
        raise ValueError(f'{flange_frame} already includes the pendant TCP; record the flange (tool0) instead')


def check_measurement(t, q, what: str = 'pose') -> None:
    """Reject non-finite values, non-unit quaternions (x, y, z, w) and implausible positions."""
    t = np.asarray(t, dtype=float)
    q = np.asarray(q, dtype=float)
    if t.shape != (3,) or q.shape != (4,) or not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
        raise ValueError(f'{what}: non-finite or malformed position/quaternion')
    if abs(np.linalg.norm(q) - 1.0) > QUAT_NORM_TOL:
        raise ValueError(f'{what}: quaternion norm {np.linalg.norm(q):.4f} is not 1')
    if np.linalg.norm(t) > MAX_POSITION_M:
        raise ValueError(f'{what}: position {np.linalg.norm(t):.2f} m from base is implausible')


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

    controller = (R (m, 3, 3), t (m, 3), idx (m,)) for the m poses that have a controller entry
    (idx = their indices in R, t); None when no pose has one. Every measurement is checked."""
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or data.get('kind') != POSES_KIND:
        raise ValueError(f'{path}: not a {POSES_KIND} file')
    check_flange_frame(str(data.get('flange_frame', '')))
    poses = data.get('poses') or []
    for i, p in enumerate(poses):
        check_measurement(p['position'], p['quaternion_xyzw'], f'{path} pose {i}')
        if 'controller_position' in p:
            check_measurement(p['controller_position'], p['controller_quaternion_xyzw'], f'{path} pose {i} (controller)')
    R = np.array([quat_to_matrix(p['quaternion_xyzw']) for p in poses]).reshape(-1, 3, 3)
    t = np.array([p['position'] for p in poses], dtype=float).reshape(-1, 3)
    idx = np.array([i for i, p in enumerate(poses) if 'controller_position' in p], dtype=int)
    controller = None
    if len(idx):
        controller = (np.array([quat_to_matrix(poses[i]['controller_quaternion_xyzw']) for i in idx]),
                      np.array([poses[i]['controller_position'] for i in idx], dtype=float), idx)
    meta = {k: v for k, v in data.items() if k != 'poses'}
    return meta, R, t, controller


# ------------------------------------------------------------------ reference TCP configuration

def load_config(path) -> dict:
    return yaml.safe_load(Path(path).read_text()) or {}


def _filled(v) -> bool:
    return v is not None and all(x is not None for x in v)


def reference_tcp(config: dict):
    """(R_tool0_tcp, t_tool0_tcp) of the first filled reference TCP, or None. Kept for old configs."""
    refs = [r for r in reference_tcps(config) if r['R'] is not None]
    return (refs[0]['R'], refs[0]['t']) if refs else None


def reference_tcps(config: dict) -> list[dict]:
    """Named reference TCPs, all relative to tool0 (the pendant TCP frame).

    New configs: `reference_tcps: [{name, position_m, rotation_vector_rad, represents, ...}]`.
    Old configs: a single `default_tcp`, assumed to represent `pointer.reference_point`.
    Each entry: name, R, t (None if not filled in), represents, pointer_tip_in_tcp_m (own pointer
    offset, or None = the shared one), plus the descriptive fields of the config entry.
    """
    raw = config.get('reference_tcps')
    if raw is None:
        legacy = config.get('default_tcp')
        raw = [] if not legacy else [{**legacy, 'name': legacy.get('name') or 'Default TCP',
                                      'represents': legacy.get('represents', (config.get('pointer') or {}).get('reference_point', 'pivoted point'))}]
    out, names = [], set()
    for r in raw:
        name = r.get('name')
        if not name or name in names:
            raise ValueError(f'reference TCP names must be unique and non-empty, got {name!r}')
        names.add(name)
        pos, rv = r.get('position_m'), r.get('rotation_vector_rad')
        filled = _filled(pos) and _filled(rv)
        own = r.get('pointer_tip_in_tcp_m')
        out.append({**r, 'name': name,
                    'R': rotvec_to_matrix(rv) if filled else None,
                    't': np.asarray(pos, dtype=float) if filled else None,
                    'pointer_tip_in_tcp_m': np.asarray(own, dtype=float) if _filled(own) else None})
    return out


def pointer_offset(config: dict) -> np.ndarray:
    """Pivoted point expressed in the frame of the physical reference point (TCP axes), m.
    Zero when no pointer is used (the pivoted point is the reference point itself)."""
    p = config.get('pointer') or {}
    if not p.get('used', False):
        return np.zeros(3)
    off = p.get('tip_in_tcp_m')
    if not _filled(off):
        raise ValueError('pointer.used is true but pointer.tip_in_tcp_m is not filled in')
    return np.asarray(off, dtype=float)


def pointer_std(config: dict):
    """1-sigma uncertainty of the pointer offset per axis (m), measured separately; None if not given.
    Zero when no pointer is used."""
    p = config.get('pointer') or {}
    if not p.get('used', False):
        return np.zeros(3)
    s = p.get('tip_in_tcp_std_m')
    return np.asarray(s, dtype=float) if _filled(s) else None


def save_yaml(path, data: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False, default_flow_style=None))
