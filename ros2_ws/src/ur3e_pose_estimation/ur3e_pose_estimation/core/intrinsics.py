"""Camera model used by PnP, built from the existing CameraInfo representation (ur3e_camera.core).

Raw vs rectified (never correct distortion twice):
- **raw image** (our default, `/camera/color/image_raw`): corners are measured in distorted pixels,
  so PnP gets K and the distortion coefficients D; OpenCV undistorts the 4 points internally.
- **rectified image** (`image_rect`): distortion was already removed when the image was resampled,
  so PnP gets the rectified projection P[:3, :3] and D = 0.

Sources (same `camera_info` format for both):
- factory intrinsics: the `camera_info` topic published by the RealSense driver;
- our calibration (ChArUco, WP3): a `camera_info` YAML file (`ur3e_camera.core.camera_info_io`),
  later republished by the calibrated relay on the same topic.
A calibration is only valid for the resolution and optical frame it was computed for.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from ur3e_camera.core.camera_info_io import CameraIntrinsics

# OpenCV accepts 4, 5, 8, 12 or 14 coefficients for these models; fisheye ('equidistant') is not
# supported by cv2.solvePnP and is refused.
SUPPORTED_MODELS = {'plumb_bob': (4, 5), 'rational_polynomial': (8, 12, 14), '': (0,), 'none': (0,)}


class CalibrationError(ValueError):
    pass


@dataclass(frozen=True)
class PnPCamera:
    K: np.ndarray            # 3×3 matrix given to PnP
    D: np.ndarray            # distortion coefficients given to PnP (zeros for rectified images)
    width: int
    height: int
    frame_id: str
    source: str              # e.g. 'camera_info_topic:/camera/color/camera_info' or 'file:<path>'
    image_is_rectified: bool
    distortion_model: str

    def metadata(self) -> dict:
        return {'source': self.source, 'width': self.width, 'height': self.height, 'frame_id': self.frame_id,
                'image_is_rectified': self.image_is_rectified, 'distortion_model': self.distortion_model,
                'K': [float(v) for v in self.K.ravel()], 'D': [float(v) for v in self.D.ravel()]}


def camera_for_pnp(intr: CameraIntrinsics, frame_id: str, source: str, image_is_rectified: bool) -> PnPCamera:
    model = (intr.distortion_model or '').lower()
    D = np.asarray(intr.D, dtype=float).ravel()
    if image_is_rectified:
        K = np.asarray(intr.P, dtype=float)[:3, :3]
        D_pnp = np.zeros(5)
    else:
        if model not in SUPPORTED_MODELS:
            raise CalibrationError(f"distortion model '{intr.distortion_model}' is not supported by solvePnP")
        if len(D) not in SUPPORTED_MODELS[model] and not (len(D) == 0 or np.allclose(D, 0)):
            raise CalibrationError(f'{len(D)} coefficients do not fit the {model} model')
        K = np.asarray(intr.K, dtype=float)
        D_pnp = D if len(D) else np.zeros(5)
    if not (np.all(np.isfinite(K)) and np.all(np.isfinite(D_pnp))) or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise CalibrationError('non-finite or non-positive intrinsics')
    return PnPCamera(K=K, D=D_pnp, width=int(intr.width), height=int(intr.height), frame_id=frame_id,
                     source=source, image_is_rectified=image_is_rectified, distortion_model=model)


def compatibility_reasons(cam: Optional[PnPCamera], width: int, height: int, frame_id: str) -> List[str]:
    """Reasons why `cam` must not be used for an image of this size and frame (empty = compatible)."""
    if cam is None:
        return ['calibration_missing']
    reasons = []
    if (int(width), int(height)) != (cam.width, cam.height):
        reasons.append('calibration_size_mismatch')
    if frame_id and cam.frame_id and frame_id != cam.frame_id:
        reasons.append('calibration_frame_mismatch')
    return reasons
