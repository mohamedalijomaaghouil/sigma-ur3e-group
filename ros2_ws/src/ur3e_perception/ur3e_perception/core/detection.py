"""Common detection interface for every perception method (ArUco, classical, deep learning).

A method fills only the fields it can measure; the others stay `None`. Consumers check the field
they need (`Detection.require`) instead of assuming a method.

| Field        | ArUco                | Classical (planned)  | DL (planned)               |
| ------------ | -------------------- | -------------------- | -------------------------- |
| bbox         | yes                  | yes                  | yes                        |
| center       | diagonal intersection| ellipse centre       | from mask / keypoints      |
| keypoints    | 4 ordered corners    | —                    | YOLO-pose keypoints        |
| contour      | marker outline       | cap contour          | mask outline               |
| mask         | —                    | segmentation         | YOLO-seg mask              |
| area_px      | polygon area         | contour area         | mask area                  |
| score        | edge support (0–1)   | —                    | network confidence         |

All image quantities are in **raw (distorted) pixels** of the image the detection came from
(OpenCV convention: u right, v down, origin at the centre of the top-left pixel). Undistortion is
the job of the consumer that needs metric geometry (pose estimation), with K and D from the paired
`camera_info`.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Sequence, Tuple

import numpy as np

ARUCO_CORNER_NAMES: Tuple[str, ...] = ('top_left', 'top_right', 'bottom_right', 'bottom_left')
"""Marker corners in the marker's own frame, the order returned by OpenCV (clockwise when the
marker is seen from the front). The order follows the marker, not the image: corner 0 stays the
same physical corner when the marker rotates."""


@dataclass(frozen=True)
class Detection:
    """One detected object in one image."""

    method: str                                   # 'aruco', 'classical', 'dl'
    label: str                                    # class, e.g. 'aruco_marker', 'cap', 'bottle'
    instance_id: Optional[int] = None             # ArUco marker ID; None when not applicable
    score: Optional[float] = None                 # confidence in [0, 1]; None when not defined
    bbox: Optional[np.ndarray] = None             # (4,) u_min, v_min, u_max, v_max [px]
    center: Optional[np.ndarray] = None           # (2,) [px]
    keypoints: Optional[np.ndarray] = None        # (K, 2) ordered semantic points [px]
    keypoint_names: Optional[Tuple[str, ...]] = None
    contour: Optional[np.ndarray] = None          # (M, 2) closed outline [px]
    mask: Optional[np.ndarray] = None             # (H, W) bool
    area_px: Optional[float] = None               # [px²]

    def __post_init__(self):
        if self.keypoints is not None:
            k = np.asarray(self.keypoints)
            if k.ndim != 2 or k.shape[1] != 2:
                raise ValueError('keypoints must have shape (K, 2)')
            if self.keypoint_names is not None and len(self.keypoint_names) != k.shape[0]:
                raise ValueError('keypoint_names must match keypoints')
        if self.center is not None and np.asarray(self.center).shape != (2,):
            raise ValueError('center must have shape (2,)')
        if self.bbox is not None and np.asarray(self.bbox).shape != (4,):
            raise ValueError('bbox must have shape (4,)')
        if self.score is not None and not 0.0 <= self.score <= 1.0:
            raise ValueError('score must be in [0, 1]')

    def require(self, *names: str) -> None:
        """Raise if one of the named optional fields is missing (e.g. `require('keypoints')`)."""
        missing = [n for n in names if getattr(self, n) is None]
        if missing:
            raise ValueError(f'{self.method} detection does not provide: {", ".join(missing)}')


@dataclass
class DetectionFrame:
    """All detections of one image, with acquisition metadata."""

    stamp: Optional[float]                 # image acquisition time [s] (ROS header.stamp); None if unknown
    frame_id: str                          # camera optical frame of the image
    image_size: Tuple[int, int]            # (width, height) [px]
    method: str
    detections: Sequence[Detection] = field(default_factory=list)
    processing_time_s: float = float('nan')   # wall time of the detection algorithm only
    rejected_candidates: int = 0              # candidates found but not decoded (diagnostics)


class TargetStatus(str, Enum):
    DETECTED = 'detected'      # exactly one instance of the target in this image
    NOT_FOUND = 'not_found'    # no instance of the target in this image
    AMBIGUOUS = 'ambiguous'    # several instances: refuse to choose


@dataclass(frozen=True)
class TargetResult:
    status: TargetStatus
    detection: Optional[Detection]
    count: int                 # number of instances of the target in the image


def select_target(frame: DetectionFrame, label: str, instance_id: Optional[int] = None) -> TargetResult:
    """Pick the target from this frame only. Never uses earlier frames."""
    matches = [d for d in frame.detections
               if d.label == label and (instance_id is None or d.instance_id == instance_id)]
    if not matches:
        return TargetResult(TargetStatus.NOT_FOUND, None, 0)
    if len(matches) > 1:
        return TargetResult(TargetStatus.AMBIGUOUS, None, len(matches))
    return TargetResult(TargetStatus.DETECTED, matches[0], 1)


@dataclass(frozen=True)
class TargetState:
    """Output of `TargetMonitor.update` for one frame."""

    status: TargetStatus
    detection: Optional[Detection]       # only from the current frame, never reused
    stamp: Optional[float]
    consecutive_misses: int              # frames since the last valid detection (0 when detected)
    last_seen_stamp: Optional[float]     # for diagnostics only; NOT a substitute detection
    lost: bool                           # misses >= lost_after_frames
    recovered: bool                      # detected now after having been lost


class TargetMonitor:
    """Explicit target-loss bookkeeping. It never predicts or holds a detection.

    A frame without a valid target gives `detection=None` immediately; `lost` becomes true after
    `lost_after_frames` consecutive misses so that a controller can distinguish a single dropped
    frame from a real loss. A controller must not command motion from a `TargetState` whose
    `detection` is None.
    """

    def __init__(self, label: str, instance_id: Optional[int] = None, lost_after_frames: int = 1):
        if lost_after_frames < 1:
            raise ValueError('lost_after_frames must be >= 1')
        self.label = label
        self.instance_id = instance_id
        self.lost_after_frames = lost_after_frames
        self._misses = 0
        self._ever_seen = False
        self._was_lost = False
        self._last_seen: Optional[float] = None
        self._last_stamp: Optional[float] = None

    def update(self, frame: DetectionFrame) -> TargetState:
        if (frame.stamp is not None and self._last_stamp is not None
                and frame.stamp < self._last_stamp):
            raise ValueError('frames must be given in acquisition order')
        self._last_stamp = frame.stamp if frame.stamp is not None else self._last_stamp
        result = select_target(frame, self.label, self.instance_id)
        if result.status is TargetStatus.DETECTED:
            recovered = self._was_lost
            self._misses = 0
            self._ever_seen = True
            self._was_lost = False
            self._last_seen = frame.stamp
            return TargetState(result.status, result.detection, frame.stamp, 0, self._last_seen,
                               lost=False, recovered=recovered)
        self._misses += 1
        lost = self._misses >= self.lost_after_frames or not self._ever_seen
        self._was_lost = self._was_lost or lost
        return TargetState(result.status, None, frame.stamp, self._misses, self._last_seen,
                           lost=lost, recovered=False)
