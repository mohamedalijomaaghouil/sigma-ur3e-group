"""Overlay drawing for detections (separate from the algorithms; used by nodes, scripts, reports)."""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from ur3e_perception.core.detection import DetectionFrame, TargetState, TargetStatus

# BGR colours
TARGET = (0, 200, 0)
OTHER = (255, 160, 0)
CENTER = (0, 0, 255)
CORNER_COLOURS = [(0, 0, 255), (0, 200, 255), (255, 0, 255), (255, 255, 0)]
STATUS_COLOURS = {
    TargetStatus.DETECTED: (0, 160, 0),
    TargetStatus.NOT_FOUND: (0, 0, 200),
    TargetStatus.AMBIGUOUS: (0, 140, 255),
}

_SUB = 4  # fixed-point bits: draw at sub-pixel positions


def _pt(p) -> tuple:
    return int(round(p[0] * (1 << _SUB))), int(round(p[1] * (1 << _SUB)))


def draw_frame(image: np.ndarray, frame: DetectionFrame, state: Optional[TargetState] = None,
               target_id: Optional[int] = None, show_latency: bool = True) -> np.ndarray:
    """Return a BGR copy of `image` with every marker, its numbered corners, the centre and a status
    banner. The target is green, other markers orange."""
    out = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
    scale = max(out.shape[:2]) / 640.0
    thick = max(1, int(round(1.5 * scale)))
    font = 0.45 * scale
    for d in frame.detections:
        is_target = target_id is None or d.instance_id == target_id
        colour = TARGET if is_target else OTHER
        if d.contour is not None:
            pts = np.array([_pt(p) for p in d.contour], np.int32).reshape(-1, 1, 2)
            cv2.polylines(out, [pts], True, colour, thick, cv2.LINE_AA, shift=_SUB)
        if d.keypoints is not None:
            for k, p in enumerate(d.keypoints):
                cv2.circle(out, _pt(p), int(4 * scale) << _SUB, CORNER_COLOURS[k % 4], -1,
                           cv2.LINE_AA, shift=_SUB)
                cv2.putText(out, str(k), (int(p[0] + 6 * scale), int(p[1] - 6 * scale)),
                            cv2.FONT_HERSHEY_SIMPLEX, font, CORNER_COLOURS[k % 4], thick, cv2.LINE_AA)
        if d.center is not None:
            c = d.center
            r = 7 * scale
            cv2.line(out, _pt((c[0] - r, c[1])), _pt((c[0] + r, c[1])), CENTER, thick, cv2.LINE_AA, _SUB)
            cv2.line(out, _pt((c[0], c[1] - r)), _pt((c[0], c[1] + r)), CENTER, thick, cv2.LINE_AA, _SUB)
            cv2.putText(out, f'id {d.instance_id}', (int(c[0] + 8 * scale), int(c[1] + 18 * scale)),
                        cv2.FONT_HERSHEY_SIMPLEX, font, colour, thick, cv2.LINE_AA)
    if state is not None:
        text = state.status.value.upper()
        if state.status is not TargetStatus.DETECTED:
            text += f'  misses={state.consecutive_misses}' + ('  LOST' if state.lost else '')
        elif state.recovered:
            text += '  (recovered)'
        if show_latency and np.isfinite(frame.processing_time_s):
            text += f'  {1e3 * frame.processing_time_s:.1f} ms'
        cv2.rectangle(out, (0, 0), (out.shape[1], int(26 * scale)), (30, 30, 30), -1)
        cv2.putText(out, text, (int(6 * scale), int(18 * scale)), cv2.FONT_HERSHEY_SIMPLEX, font * 1.2,
                    STATUS_COLOURS[state.status], thick, cv2.LINE_AA)
    return out
