"""Synthetic helpers for tests (synthetic camera and marker size, documented as such)."""
import numpy as np

from ur3e_camera.core.camera_info_io import CameraIntrinsics
from ur3e_perception.core import synthetic as S
from ur3e_perception.core.detection import ARUCO_CORNER_NAMES, Detection, DetectionFrame, TargetMonitor
from ur3e_pose_estimation.core.intrinsics import camera_for_pnp
from ur3e_pose_estimation.core.marker_model import MarkerModel

SIDE = 0.05                                           # synthetic marker side [m]
CAM = S.PinholeCamera.centered(640, 480, 600.0)       # synthetic camera
MODEL = MarkerModel(SIDE)
FRAME = 'camera_color_optical_frame'


def pnp_camera(D=None):
    intr = CameraIntrinsics(640, 480, CAM.K, np.zeros(5) if D is None else D)
    return camera_for_pnp(intr, FRAME, 'test', False)


def corners_for(T, D=None, noise=0.0, rng=None):
    import cv2
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    uv, _ = cv2.projectPoints(MODEL.object_points, rvec, T[:3, 3], CAM.K, np.zeros(5) if D is None else D)
    uv = uv.reshape(4, 2)
    if noise:
        uv = uv + (rng or np.random.default_rng(0)).normal(0, noise, uv.shape)
    return uv


def target_state(corners, stamp, score=1.0, monitor=None, n=1):
    dets = [Detection('aruco', 'aruco_marker', instance_id=0, score=score, keypoints=np.asarray(corners, float),
                      keypoint_names=ARUCO_CORNER_NAMES, center=np.asarray(corners).mean(0))
            for _ in range(n)] if corners is not None else []
    frame = DetectionFrame(stamp, FRAME, (640, 480), 'aruco', dets)
    return (monitor or TargetMonitor('aruco_marker', 0)).update(frame)
