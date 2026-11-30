"""Marker pose estimation with validity checks: one `PoseResult` per image, never a reused pose.

Ambiguity policy (IPPE gives two candidates): if the second explains the corners almost as well,
(1) with a recent valid pose, take the candidate closer to it; (2) otherwise accept the best one only if
the two candidates are within `ambiguity_tolerance_deg` (the orientation error is then bounded by that
angle, reported as a warning); (3) otherwise the pose is invalid.

Pipeline for one image (the detection comes from ur3e_perception.core):
  target state → calibration check → geometry check → PnP → numeric / depth / reprojection checks
  → ambiguity handling → edge support → stale / ordering → temporal consistency → result.

`PoseResult.T_cam_marker` is set only when the pose is valid. The best candidate is always kept in
`PoseResult.candidate` for diagnostics and experiments (raw estimate), but must not be used for
control when `valid` is False.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from ur3e_geometry.transforms import angle_between, invert_transform, matrix_to_quat
from ur3e_perception.core.detection import TargetState, TargetStatus
from ur3e_perception.core.geometry2d import side_lengths
from ur3e_pose_estimation.core import pnp, validity as V
from ur3e_pose_estimation.core.intrinsics import PnPCamera, compatibility_reasons
from ur3e_pose_estimation.core.marker_model import MarkerModel


@dataclass
class PoseResult:
    stamp: Optional[float]
    frame_id: str
    method: str
    valid: bool
    reasons: Tuple[str, ...]
    warnings: Tuple[str, ...] = ()
    T_cam_marker: Optional[np.ndarray] = None      # only when valid
    candidate: Optional[pnp.PnPSolution] = None     # best candidate (raw), also when invalid
    alternative: Optional[pnp.PnPSolution] = None   # second IPPE solution, if any
    ambiguity: Optional[V.Ambiguity] = None
    chosen_by: str = ''                             # 'min_reprojection' | 'history'
    edge_support: Optional[float] = None
    marker_side_px: Optional[float] = None
    min_depth_m: Optional[float] = None
    image_age_s: Optional[float] = None
    target_status: str = ''
    recovered: bool = False
    extras: dict = field(default_factory=dict)

    @property
    def T_marker_cam(self) -> Optional[np.ndarray]:
        return None if self.T_cam_marker is None else invert_transform(self.T_cam_marker)

    @property
    def translation(self) -> Optional[np.ndarray]:
        return None if self.T_cam_marker is None else self.T_cam_marker[:3, 3].copy()

    @property
    def quat_xyzw(self) -> Optional[np.ndarray]:
        return None if self.T_cam_marker is None else matrix_to_quat(self.T_cam_marker[:3, :3])


class MarkerPoseEstimator:
    def __init__(self, model: MarkerModel, method: str = 'ippe_square_lm',
                 checks: V.PoseCheckConfig = V.PoseCheckConfig()):
        if method not in pnp.METHODS:
            raise ValueError(f'unknown method {method}')
        self.model, self.method, self.cfg = model, method, checks
        self._last_valid: Optional[Tuple[np.ndarray, float]] = None
        self._last_stamp: Optional[float] = None
        self._relock: deque = deque(maxlen=max(1, checks.relock_frames))

    def reset(self):
        self._last_valid, self._last_stamp = None, None
        self._relock.clear()

    def _history(self, stamp: Optional[float]) -> Optional[Tuple[np.ndarray, float]]:
        if self._last_valid is None or stamp is None:
            return None
        if stamp - self._last_valid[1] > self.cfg.history_timeout_s:
            return None
        return self._last_valid

    def estimate(self, target: TargetState, image_size, frame_id: str, camera: Optional[PnPCamera],
                 now: Optional[float] = None) -> PoseResult:
        stamp = target.stamp
        cfg = self.cfg
        reasons: List[str] = []
        warnings: List[str] = []
        base = dict(stamp=stamp, frame_id=frame_id, method=self.method, target_status=target.status.value,
                    recovered=target.recovered)
        age = (now - stamp) if (now is not None and stamp is not None) else None

        # ordering and staleness (checked first, also when nothing is detected)
        if stamp is not None and self._last_stamp is not None and stamp <= self._last_stamp:
            reasons.append('non_increasing_stamp')
        if age is not None and age > cfg.max_image_age_s:
            reasons.append('stale_image')
        if stamp is not None and (self._last_stamp is None or stamp > self._last_stamp):
            self._last_stamp = stamp

        if target.status is TargetStatus.AMBIGUOUS:
            return PoseResult(valid=False, reasons=tuple(reasons + ['duplicate_target']), image_age_s=age, **base)
        if target.detection is None:
            if self._history(stamp) is None:
                self._relock.clear()
            return PoseResult(valid=False, reasons=tuple(reasons + ['target_not_found']), image_age_s=age, **base)

        det = target.detection
        corners = det.keypoints
        side_px = float(np.min(side_lengths(corners)))
        reasons += compatibility_reasons(camera, image_size[0], image_size[1], frame_id)
        reasons += V.geometry_reasons(corners, cfg)
        if camera is None or 'calibration_size_mismatch' in reasons or any(r.startswith('quad_') for r in reasons):
            return PoseResult(valid=False, reasons=tuple(reasons), marker_side_px=side_px, image_age_s=age,
                              edge_support=det.score, **base)

        sols = pnp.solve(self.method, corners, camera.K, camera.D, self.model)
        if not sols:
            return PoseResult(valid=False, reasons=tuple(reasons + ['pnp_failed']), marker_side_px=side_px,
                              image_age_s=age, edge_support=det.score, **base)
        amb = V.assess_ambiguity(sols, cfg)
        chosen, alt, chosen_by = sols[0], (sols[1] if len(sols) > 1 else None), 'min_reprojection'
        hist = self._history(stamp)
        if amb.ambiguous:
            if cfg.resolve_ambiguity_with_history and hist is not None and alt is not None:
                d_best = angle_between(hist[0][:3, :3], sols[0].R)
                d_alt = angle_between(hist[0][:3, :3], sols[1].R)
                if d_alt < d_best:
                    chosen, alt = sols[1], sols[0]
                chosen_by = 'history'
                warnings.append('ambiguity_resolved_by_history')
            elif amb.angle_deg is not None and amb.angle_deg <= cfg.ambiguity_tolerance_deg:
                warnings.append('ambiguity_within_tolerance')     # orientation uncertain by ~amb.angle_deg
            else:
                reasons.append('pose_ambiguous')

        numeric = V.numeric_reasons(chosen)
        reasons += numeric
        if not numeric:
            reasons += V.depth_reasons(chosen, self.model.object_points, cfg)
            reasons += V.reprojection_reasons(chosen, cfg)
        if det.score is not None and det.score < cfg.min_edge_support:
            reasons.append('edge_support_low')

        result = PoseResult(valid=False, reasons=(), candidate=chosen, alternative=alt, ambiguity=amb,
                            chosen_by=chosen_by, edge_support=det.score, marker_side_px=side_px,
                            min_depth_m=None if numeric else V.min_corner_depth(chosen, self.model.object_points),
                            image_age_s=age, **base)

        if not reasons and stamp is not None:
            if hist is None:
                if self._last_valid is not None:
                    warnings.append('history_reset')
                self._relock.clear()
            elif V.is_jump(hist[0], hist[1], chosen.T_cam_marker, stamp, cfg):
                prev = self._relock[-1] if self._relock else None
                consistent = prev is not None and not V.is_jump(prev[0], prev[1], chosen.T_cam_marker, stamp, cfg)
                if not consistent:
                    self._relock.clear()
                self._relock.append((chosen.T_cam_marker, stamp))
                if len(self._relock) >= cfg.relock_frames:
                    warnings.append('relocked_after_jump')
                    self._relock.clear()
                else:
                    reasons.append('pose_discontinuity')
            else:
                self._relock.clear()

        result.reasons = tuple(reasons)
        result.warnings = tuple(warnings)
        if not reasons:
            result.valid = True
            result.T_cam_marker = chosen.T_cam_marker.copy()
            if stamp is not None:
                self._last_valid = (chosen.T_cam_marker.copy(), stamp)
        return result
