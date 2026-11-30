"""ArUco marker detection (no ROS). Works with both OpenCV ArUco APIs:

- OpenCV >= 4.7: `cv2.aruco.ArucoDetector` (pip `opencv-contrib-python` 4.8.1 on the dev laptop);
- OpenCV < 4.7: `cv2.aruco.detectMarkers` (apt `python3-opencv` 4.5.4 on Ubuntu 22.04 / Humble).

The detector does **not** need camera calibration: it returns image measurements only (corners,
centre, contour, area) in raw pixels. Pose estimation (solvePnP) is a separate stage that needs K, D
and the physical marker size.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, fields
from typing import Any, Dict, Optional

import cv2
import numpy as np

from ur3e_perception.core.detection import (
    ARUCO_CORNER_NAMES, Detection, DetectionFrame,
)
from ur3e_perception.core.geometry2d import bounding_box, diagonal_intersection, polygon_area
from ur3e_perception.core.quality import edge_support

METHOD = 'aruco'
LABEL = 'aruco_marker'

_REFINEMENT = {
    'none': 'CORNER_REFINE_NONE',
    'subpix': 'CORNER_REFINE_SUBPIX',
    'contour': 'CORNER_REFINE_CONTOUR',
    'apriltag': 'CORNER_REFINE_APRILTAG',
}


def opencv_aruco_api() -> str:
    """'detector' (OpenCV >= 4.7 object API) or 'legacy' (free functions)."""
    if not hasattr(cv2, 'aruco'):
        raise ImportError('cv2.aruco is missing: install opencv-contrib-python or apt python3-opencv')
    return 'detector' if hasattr(cv2.aruco, 'ArucoDetector') else 'legacy'


def get_dictionary(name: str):
    if not name.startswith('DICT_') or not hasattr(cv2.aruco, name):
        raise ValueError(f'unknown ArUco dictionary: {name}')
    ident = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, 'getPredefinedDictionary'):
        return cv2.aruco.getPredefinedDictionary(ident)
    return cv2.aruco.Dictionary_get(ident)  # pragma: no cover - very old OpenCV


def marker_image(dictionary_name: str, marker_id: int, side_px: int, border_bits: int = 1) -> np.ndarray:
    """Marker bitmap (uint8, black/white) filling the whole image, for synthetic tests."""
    d = get_dictionary(dictionary_name)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(d, marker_id, side_px, borderBits=border_bits)
    return cv2.aruco.drawMarker(d, marker_id, side_px, borderBits=border_bits)  # OpenCV < 4.7


@dataclass(frozen=True)
class ArucoConfig:
    """Detector parameters. Defaults: the physical cube (DICT_4X4_50, ID 0). No marker size here:
    detection does not need it, and the physical size is still to be measured."""

    dictionary: str = 'DICT_4X4_50'
    target_id: int = 0
    corner_refinement: str = 'subpix'        # none | subpix | contour | apriltag
    refinement_win_size: int = 5             # half window of cornerSubPix [px]
    refinement_max_iterations: int = 30
    refinement_min_accuracy: float = 0.01    # [px]
    min_marker_perimeter_rate: float = 0.03  # OpenCV default; perimeter / max(image side)
    lost_after_frames: int = 1               # consecutive misses before 'lost' is raised
    edge_support: bool = True                # fill Detection.score with the edge-support score (quality.py)

    def __post_init__(self):
        if self.corner_refinement not in _REFINEMENT:
            raise ValueError(f'corner_refinement must be one of {sorted(_REFINEMENT)}')
        get_dictionary(self.dictionary)
        if self.target_id < 0:
            raise ValueError('target_id must be >= 0')
        if self.refinement_win_size < 1 or self.refinement_max_iterations < 1:
            raise ValueError('refinement window and iterations must be >= 1')

    @classmethod
    def from_dict(cls, data: Optional[Dict[str, Any]]) -> 'ArucoConfig':
        data = dict(data or {})
        known = {f.name for f in fields(cls)}
        unknown = set(data) - known
        if unknown:
            raise ValueError(f'unknown ArUco parameters: {sorted(unknown)}')
        return cls(**data)


class ArucoMarkerDetector:
    """Detect every marker of the configured dictionary in an image.

    Returns all markers (multiple-marker handling); choosing the target is done by
    `detection.select_target` / `TargetMonitor`, so an image with two markers of the target ID is
    reported as ambiguous instead of silently picking one.
    """

    def __init__(self, config: ArucoConfig = ArucoConfig()):
        self.config = config
        self.api = opencv_aruco_api()
        self._dictionary = get_dictionary(config.dictionary)
        params = (cv2.aruco.DetectorParameters() if self.api == 'detector'
                  else cv2.aruco.DetectorParameters_create())
        params.cornerRefinementMethod = getattr(cv2.aruco, _REFINEMENT[config.corner_refinement])
        params.cornerRefinementWinSize = config.refinement_win_size
        params.cornerRefinementMaxIterations = config.refinement_max_iterations
        params.cornerRefinementMinAccuracy = config.refinement_min_accuracy
        params.minMarkerPerimeterRate = config.min_marker_perimeter_rate
        self._params = params
        if self.api == 'detector':
            self._detector = cv2.aruco.ArucoDetector(self._dictionary, params)
        self.n_bits = int(self._dictionary.markerSize)

    def _detect_raw(self, gray: np.ndarray):
        if self.api == 'detector':
            return self._detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self._dictionary, parameters=self._params)

    def detect(self, image: np.ndarray, stamp: Optional[float] = None, frame_id: str = '') -> DetectionFrame:
        """`image`: grayscale (H, W) or BGR (H, W, 3) uint8. `stamp`: acquisition time [s]."""
        if image is None or image.ndim not in (2, 3):
            raise ValueError('image must be a (H, W) or (H, W, 3) array')
        t0 = time.perf_counter()
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = self._detect_raw(gray)
        detections = []
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                c = c.reshape(4, 2).astype(np.float64)
                score = (edge_support(gray, c, self.n_bits).score if self.config.edge_support else None)
                detections.append(self._to_detection(c, int(i), score))
        dt = time.perf_counter() - t0
        h, w = gray.shape[:2]
        return DetectionFrame(stamp=stamp, frame_id=frame_id, image_size=(w, h), method=METHOD,
                              detections=detections, processing_time_s=dt,
                              rejected_candidates=len(rejected) if rejected is not None else 0)

    @staticmethod
    def _to_detection(corners: np.ndarray, marker_id: int, score=None) -> Detection:
        return Detection(
            method=METHOD, label=LABEL, instance_id=marker_id, score=score,
            bbox=bounding_box(corners),
            center=diagonal_intersection(corners),
            keypoints=corners, keypoint_names=ARUCO_CORNER_NAMES,
            contour=corners.copy(),
            area_px=polygon_area(corners),
        )
