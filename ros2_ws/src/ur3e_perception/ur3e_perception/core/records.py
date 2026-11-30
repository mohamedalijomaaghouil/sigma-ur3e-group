"""Flat CSV rows for detection results (shared by the offline script and experiments)."""
from __future__ import annotations

import math
from typing import Dict, Optional

from ur3e_perception.core.detection import DetectionFrame, TargetState

CSV_FIELDS = [
    'frame', 'source', 'stamp_s', 'status', 'lost', 'consecutive_misses', 'n_markers', 'marker_ids',
    'target_id', 'c0_u', 'c0_v', 'c1_u', 'c1_v', 'c2_u', 'c2_v', 'c3_u', 'c3_v',
    'center_u', 'center_v', 'area_px', 'processing_ms',
]


def _f(x: Optional[float]) -> str:
    return '' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.4f}'


def frame_row(index: int, source: str, frame: DetectionFrame, state: TargetState,
              target_id: int) -> Dict[str, str]:
    row = {k: '' for k in CSV_FIELDS}
    row.update(frame=str(index), source=source, stamp_s=_f(frame.stamp), status=state.status.value,
               lost=str(int(state.lost)), consecutive_misses=str(state.consecutive_misses),
               n_markers=str(len(frame.detections)),
               marker_ids=' '.join(str(d.instance_id) for d in frame.detections),
               target_id=str(target_id), processing_ms=_f(1e3 * frame.processing_time_s))
    d = state.detection
    if d is not None:
        for k, (u, v) in enumerate(d.keypoints):
            row[f'c{k}_u'], row[f'c{k}_v'] = _f(u), _f(v)
        row['center_u'], row['center_v'] = _f(d.center[0]), _f(d.center[1])
        row['area_px'] = _f(d.area_px)
    return row
