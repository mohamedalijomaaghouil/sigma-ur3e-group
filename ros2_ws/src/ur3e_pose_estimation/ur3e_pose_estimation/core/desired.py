"""Desired relative pose between the camera and the marker.

Stored quantity: **T_camdes_marker**, the pose of the marker in the desired camera optical frame
`camera_desired` — the same convention as the measured T_cam_marker, so that the two are directly
comparable (at convergence T_cam_marker = T_camdes_marker). The inverse T_marker_camdes (desired
camera pose in the marker frame) is written to the file too, for readability.

Two ways to define it:
A. manual: a YAML file giving either the marker in the desired camera frame (`marker_in_camera`) or
   the desired camera in the marker frame (`camera_in_marker`), as translation [m] + quaternion
   (x, y, z, w) or rotation vector [rad];
B. teach: place the camera by hand, collect N consecutive valid and stable measurements, average
   them (mean translation, Markley rotation mean) and save.

A desired pose is tied to the marker size it was taught with (translations scale with it): loading
one with a different `marker_side_m` is refused. The calibration used is stored as metadata.
"""
from __future__ import annotations

import datetime as dt
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import yaml

from ur3e_geometry.transforms import (angle_between, average_transforms, invert_transform, quat_to_matrix,
                                      rotvec_to_matrix, transform_to_tq, make_transform)

SCHEMA = 'ur3e_desired_marker_pose/1'
CONVENTIONS = {
    'stored_transform': 'T_camdes_marker: pose of the marker in the desired camera optical frame '
                        '(p_camdes = T_camdes_marker * p_marker)',
    'units': 'SI (m, rad); quaternion order x, y, z, w',
    'camera_frame': 'optical: x right, y down, z forward (REP 103)',
    'marker_frame': 'origin at the centre of the black square, x from corner 0 to corner 1, '
                    'y from corner 3 to corner 0, z out of the marker face (towards the camera)',
}


@dataclass
class DesiredPose:
    T_camdes_marker: np.ndarray
    marker_side_m: float
    dictionary: str
    marker_id: int
    method: str                               # 'manual' | 'teach'
    calibration: dict = field(default_factory=dict)
    teach: dict = field(default_factory=dict)
    created: str = ''
    note: str = ''

    @property
    def T_marker_camdes(self) -> np.ndarray:
        return invert_transform(self.T_camdes_marker)

    def to_dict(self) -> dict:
        t, q = transform_to_tq(self.T_camdes_marker)
        ti, qi = transform_to_tq(self.T_marker_camdes)
        return {
            'schema': SCHEMA, 'created': self.created, 'method': self.method, 'note': self.note,
            'conventions': CONVENTIONS,
            'target': {'dictionary': self.dictionary, 'marker_id': int(self.marker_id),
                       'marker_side_m': float(self.marker_side_m)},
            'T_camdes_marker': {'translation_m': [float(v) for v in t], 'quaternion_xyzw': [float(v) for v in q]},
            'T_marker_camdes': {'translation_m': [float(v) for v in ti], 'quaternion_xyzw': [float(v) for v in qi]},
            'teach': self.teach, 'calibration': self.calibration,
        }

    def save(self, path) -> Path:
        path = Path(path)
        if path.exists():
            raise FileExistsError(f'{path} exists; desired poses are never overwritten')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(self.to_dict(), sort_keys=False))
        return path


def _rotation(spec: dict) -> np.ndarray:
    if 'quaternion_xyzw' in spec:
        return quat_to_matrix(spec['quaternion_xyzw'])
    if 'rotvec_rad' in spec:
        return rotvec_to_matrix(spec['rotvec_rad'])
    raise ValueError('orientation needs quaternion_xyzw or rotvec_rad')


def from_dict(d: dict) -> DesiredPose:
    """Read a file written by `save` or a manual specification:

        target: {dictionary: DICT_4X4_50, marker_id: 0, marker_side_m: <measured>}
        manual:
          expressed_as: camera_in_marker       # or marker_in_camera
          translation_m: [0.0, 0.0, 0.25]
          quaternion_xyzw: [1.0, 0.0, 0.0, 0.0]   # or rotvec_rad: [...]
    """
    tgt = d['target']
    if 'T_camdes_marker' in d:
        s = d['T_camdes_marker']
        T = make_transform(_rotation(s), s['translation_m'])
        method = d.get('method', 'manual')
    elif 'manual' in d:
        s = d['manual']
        T = make_transform(_rotation(s), s['translation_m'])
        kind = s.get('expressed_as')
        if kind == 'camera_in_marker':
            T = invert_transform(T)
        elif kind != 'marker_in_camera':
            raise ValueError("manual.expressed_as must be 'camera_in_marker' or 'marker_in_camera'")
        method = 'manual'
    else:
        raise ValueError('no T_camdes_marker or manual section')
    if T[2, 3] <= 0:
        raise ValueError('the marker must be in front of the desired camera (z > 0)')
    return DesiredPose(T, float(tgt['marker_side_m']), tgt.get('dictionary', 'DICT_4X4_50'),
                       int(tgt.get('marker_id', 0)), method, d.get('calibration', {}), d.get('teach', {}),
                       d.get('created', ''), d.get('note', ''))


def load(path, marker_side_m: float, dictionary: str, marker_id: int) -> DesiredPose:
    dp = from_dict(yaml.safe_load(Path(path).read_text()))
    if not np.isclose(dp.marker_side_m, marker_side_m, rtol=1e-6):
        raise ValueError(f'desired pose was defined for a {dp.marker_side_m} m marker, not {marker_side_m} m')
    if dp.dictionary != dictionary or dp.marker_id != marker_id:
        raise ValueError('desired pose belongs to another marker')
    return dp


def pose_difference(T_cam_marker: np.ndarray, T_camdes_marker: np.ndarray) -> Tuple[np.ndarray, float, float]:
    """For DISPLAY only (not the PBVS law): the desired camera pose in the current camera frame,
    T_cam_camdes = T_cam_marker · inv(T_camdes_marker). Returns (T_cam_camdes, |translation| [m],
    rotation angle [rad]); both are zero when the camera is at the desired pose.

    Note: |translation| is a CAMERA displacement; it contains a lever arm (marker distance × rotation
    difference), so orientation noise of the marker shows up in it. `marker_offset` gives the
    difference of the marker positions (t − t*), which has no lever arm."""
    T = T_cam_marker @ invert_transform(T_camdes_marker)
    return T, float(np.linalg.norm(T[:3, 3])), float(angle_between(np.eye(3), T[:3, :3]))


def marker_offset(T_cam_marker: np.ndarray, T_camdes_marker: np.ndarray) -> float:
    """|t − t*|: distance between the current and desired marker positions in their camera frames [m]."""
    return float(np.linalg.norm(np.asarray(T_cam_marker)[:3, 3] - np.asarray(T_camdes_marker)[:3, 3]))


class TeachSession:
    """Collect `n_samples` consecutive valid poses and average them if camera and marker were still.

    Stillness is judged by DRIFT (the means of the first and second halves must agree), not by the
    per-sample spread: near a face-on view the orientation noise of a small marker is around 1 deg per
    frame, which averaging removes, while a slow motion shows up as a difference between the halves.
    The per-sample spread only has to stay plausible."""

    def __init__(self, n_samples: int = 60, max_translation_std_m: float = 0.002,
                 max_rotation_rms_deg: float = 2.0, max_gap_s: float = 0.2,
                 max_translation_drift_m: float = 0.001, max_rotation_drift_deg: float = 0.5):
        if n_samples < 4:
            raise ValueError('n_samples must be >= 4')
        self.n, self.max_t, self.max_r, self.max_gap = n_samples, max_translation_std_m, max_rotation_rms_deg, max_gap_s
        self.max_dt, self.max_dr = max_translation_drift_m, max_rotation_drift_deg
        self.samples: List[Tuple[np.ndarray, float]] = []
        self.restarts = 0

    @property
    def done(self) -> bool:
        return len(self.samples) >= self.n

    def add(self, T_cam_marker: Optional[np.ndarray], stamp: float) -> None:
        """Add one frame. An invalid frame (None) or a gap restarts the collection."""
        if T_cam_marker is None or (self.samples and stamp - self.samples[-1][1] > self.max_gap):
            if self.samples:
                self.restarts += 1
            self.samples = []
            if T_cam_marker is None:
                return
        self.samples.append((np.asarray(T_cam_marker, float), float(stamp)))

    def result(self, marker_side_m: float, dictionary: str, marker_id: int, calibration: dict) -> DesiredPose:
        if not self.done:
            raise RuntimeError('not enough samples')
        Ts = [s[0] for s in self.samples]
        T_mean, t_std, r_rms = average_transforms(Ts)
        h = len(Ts) // 2
        A, B = average_transforms(Ts[:h])[0], average_transforms(Ts[h:])[0]
        drift_t = float(np.linalg.norm(A[:3, 3] - B[:3, 3]))
        drift_r = float(np.degrees(angle_between(A[:3, :3], B[:3, :3])))
        stats = {'samples': len(Ts), 'duration_s': self.samples[-1][1] - self.samples[0][1],
                 'translation_std_m': [float(v) for v in t_std], 'rotation_rms_deg': float(np.degrees(r_rms)),
                 'translation_drift_m': drift_t, 'rotation_drift_deg': drift_r,
                 'stamp_first': self.samples[0][1], 'stamp_last': self.samples[-1][1], 'restarts': self.restarts}
        if (float(np.max(t_std)) > self.max_t or np.degrees(r_rms) > self.max_r
                or drift_t > self.max_dt or drift_r > self.max_dr):
            raise ValueError(f'camera or marker not stable enough: {stats}')
        return DesiredPose(T_mean, marker_side_m, dictionary, marker_id, 'teach', calibration, stats,
                           dt.datetime.now().isoformat(timespec='seconds'))
