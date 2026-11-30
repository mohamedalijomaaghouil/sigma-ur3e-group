"""Pose validity checks (pure functions). Thresholds are PRELIMINARY: tuned on synthetic data
(experiments/pose/2026-11-30_aruco_pose_synthetic) and to be confirmed on physical data.

Each check returns a list of reason strings (empty = passed). Reprojection error alone is not
trusted: a corner moved along the marker's own edge by an occluder can still fit a square, so the
edge-support score (image evidence) and the temporal consistency check are applied as well.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any, Dict, List, Optional

import numpy as np

from ur3e_geometry.transforms import angle_between, is_rotation_matrix, transform_points
from ur3e_perception.core.geometry2d import is_convex, side_lengths
from ur3e_pose_estimation.core.pnp import PnPSolution


@dataclass(frozen=True)
class PoseCheckConfig:
    min_depth_m: float = 0.02               # every corner at least this far in front of the camera
    max_reproj_rms_px: float = 1.0
    max_reproj_corner_px: float = 2.0
    ambiguity_ratio: float = 2.0            # ambiguous if rms_alt < max(ratio · rms_best, ambiguity_abs_px)
    ambiguity_abs_px: float = 0.3
    ambiguity_same_pose_deg: float = 3.0    # two candidates closer than this are the same pose
    ambiguity_tolerance_deg: float = 10.0   # ambiguous but candidates closer than this: accept best (bounded error)
    resolve_ambiguity_with_history: bool = True
    min_side_px: float = 20.0
    min_corner_angle_deg: float = 20.0
    max_side_ratio: float = 5.0
    min_edge_support: float = 0.85          # Detection.score from ur3e_perception (None = check skipped)
    max_image_age_s: float = 0.15
    history_timeout_s: float = 0.5          # older last-valid pose = no history (fresh start)
    max_linear_speed_mps: float = 1.0
    max_angular_speed_dps: float = 180.0
    jump_margin_m: float = 0.01
    jump_margin_deg: float = 5.0
    relock_frames: int = 3                  # consecutive consistent poses needed to accept a jump

    @classmethod
    def from_dict(cls, d: Optional[Dict[str, Any]]) -> 'PoseCheckConfig':
        d = dict(d or {})
        unknown = set(d) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f'unknown pose check parameters: {sorted(unknown)}')
        return cls(**d)


def geometry_reasons(corners_px, cfg: PoseCheckConfig) -> List[str]:
    """Small or degenerate image quadrilateral."""
    c = np.asarray(corners_px, float).reshape(4, 2)
    if not np.all(np.isfinite(c)):
        return ['corners_not_finite']
    s = side_lengths(c)
    out = []
    if s.min() < cfg.min_side_px:
        out.append('marker_too_small')
    if not is_convex(c):
        out.append('quad_not_convex')
        return out
    if s.max() / max(s.min(), 1e-9) > cfg.max_side_ratio:
        out.append('quad_degenerate_sides')
    ang = []
    for i in range(4):
        a, b = c[i - 1] - c[i], c[(i + 1) % 4] - c[i]
        ang.append(np.degrees(np.arccos(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)), -1, 1))))
    if min(ang) < cfg.min_corner_angle_deg:
        out.append('quad_degenerate_angle')
    return out


def numeric_reasons(sol: PnPSolution) -> List[str]:
    T = sol.T_cam_marker
    if not np.all(np.isfinite(T)) or not np.isfinite(sol.rms_px):
        return ['pose_not_finite']
    if not is_rotation_matrix(T[:3, :3], tol=1e-6):
        return ['rotation_not_orthonormal']
    return []


def min_corner_depth(sol: PnPSolution, object_points) -> float:
    return float(transform_points(sol.T_cam_marker, object_points)[:, 2].min())


def depth_reasons(sol: PnPSolution, object_points, cfg: PoseCheckConfig) -> List[str]:
    return [] if min_corner_depth(sol, object_points) >= cfg.min_depth_m else ['corner_behind_or_too_close']


def reprojection_reasons(sol: PnPSolution, cfg: PoseCheckConfig) -> List[str]:
    out = []
    if sol.rms_px > cfg.max_reproj_rms_px:
        out.append('reprojection_rms_high')
    if float(np.max(sol.reproj_px)) > cfg.max_reproj_corner_px:
        out.append('reprojection_corner_high')
    return out


@dataclass(frozen=True)
class Ambiguity:
    ambiguous: bool
    ratio: Optional[float]           # rms_alt / rms_best (None: single solution)
    angle_deg: Optional[float]       # rotation between the two candidates


def assess_ambiguity(sols: List[PnPSolution], cfg: PoseCheckConfig) -> Ambiguity:
    if len(sols) < 2:
        return Ambiguity(False, None, None)
    best, alt = sols[0], sols[1]
    ang = float(np.degrees(angle_between(best.R, alt.R)))
    ratio = alt.rms_px / max(best.rms_px, 1e-12)
    if ang < cfg.ambiguity_same_pose_deg:
        return Ambiguity(False, ratio, ang)
    amb = alt.rms_px < max(cfg.ambiguity_ratio * best.rms_px, cfg.ambiguity_abs_px)
    return Ambiguity(bool(amb), ratio, ang)


def is_jump(T_prev, stamp_prev, T_new, stamp_new, cfg: PoseCheckConfig) -> bool:
    dt = max(0.0, stamp_new - stamp_prev)
    dtr = float(np.linalg.norm(T_new[:3, 3] - T_prev[:3, 3]))
    drot = float(np.degrees(angle_between(T_prev[:3, :3], T_new[:3, :3])))
    return (dtr > cfg.max_linear_speed_mps * dt + cfg.jump_margin_m
            or drot > cfg.max_angular_speed_dps * dt + cfg.jump_margin_deg)
