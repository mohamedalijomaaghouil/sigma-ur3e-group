"""One flat CSV row per image for pose results (node log, offline script, experiments)."""
from __future__ import annotations

from typing import Dict, Optional

import numpy as np

from ur3e_geometry.transforms import matrix_to_quat
from ur3e_pose_estimation.core.estimator import PoseResult

FIELDS = (['stamp_s', 'method', 'valid', 'reasons', 'warnings', 'target_status', 'chosen_by',
           'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw',                 # chosen candidate (raw), also if invalid
           'rms_px', 'max_px', 'alt_tx', 'alt_ty', 'alt_tz', 'alt_qx', 'alt_qy', 'alt_qz', 'alt_qw', 'alt_rms_px',
           'ambiguous', 'ambiguity_ratio', 'ambiguity_angle_deg', 'edge_support', 'marker_side_px',
           'min_depth_m', 'image_age_ms', 'processing_ms']
          + [f'c{k}_{a}' for k in range(4) for a in 'uv'])


def _f(x, fmt='.6f'):
    return '' if x is None or (isinstance(x, float) and not np.isfinite(x)) else format(x, fmt)


def row(res: PoseResult, corners=None, processing_s: Optional[float] = None) -> Dict[str, str]:
    r = {k: '' for k in FIELDS}
    r.update(stamp_s=_f(res.stamp), method=res.method, valid=str(int(res.valid)), reasons=' '.join(res.reasons),
             warnings=' '.join(res.warnings), target_status=res.target_status, chosen_by=res.chosen_by,
             edge_support=_f(res.edge_support, '.4f'), marker_side_px=_f(res.marker_side_px, '.2f'),
             min_depth_m=_f(res.min_depth_m),
             image_age_ms=_f(None if res.image_age_s is None else 1e3 * res.image_age_s, '.3f'),
             processing_ms=_f(None if processing_s is None else 1e3 * processing_s, '.3f'))
    for prefix, sol in (('', res.candidate), ('alt_', res.alternative)):
        if sol is None:
            continue
        q = matrix_to_quat(sol.R)
        r.update({f'{prefix}tx': _f(sol.t[0]), f'{prefix}ty': _f(sol.t[1]), f'{prefix}tz': _f(sol.t[2]),
                  f'{prefix}qx': _f(q[0]), f'{prefix}qy': _f(q[1]), f'{prefix}qz': _f(q[2]), f'{prefix}qw': _f(q[3]),
                  f'{prefix}rms_px': _f(sol.rms_px, '.5f')})
    if res.candidate is not None:
        r['max_px'] = _f(float(np.max(res.candidate.reproj_px)), '.5f')
    if res.ambiguity is not None:
        r.update(ambiguous=str(int(res.ambiguity.ambiguous)), ambiguity_ratio=_f(res.ambiguity.ratio, '.4f'),
                 ambiguity_angle_deg=_f(res.ambiguity.angle_deg, '.3f'))
    if corners is not None:
        for k, (u, v) in enumerate(np.asarray(corners).reshape(4, 2)):
            r[f'c{k}_u'], r[f'c{k}_v'] = _f(u, '.4f'), _f(v, '.4f')
    return r
