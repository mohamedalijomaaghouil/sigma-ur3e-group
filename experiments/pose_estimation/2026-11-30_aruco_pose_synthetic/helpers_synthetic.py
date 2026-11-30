"""Helper: a TargetState from raw corners (for corner-noise studies without rendering)."""
import numpy as np

from ur3e_perception.core.detection import ARUCO_CORNER_NAMES, Detection, DetectionFrame, TargetMonitor


def state_from_corners(c, stamp=0.0, score=None):
    d = Detection('aruco', 'aruco_marker', instance_id=0, score=score, keypoints=np.asarray(c, float),
                  keypoint_names=ARUCO_CORNER_NAMES, center=np.asarray(c).mean(0))
    return TargetMonitor('aruco_marker', 0).update(DetectionFrame(stamp, 'synthetic_camera', (640, 480), 'aruco', [d]))
