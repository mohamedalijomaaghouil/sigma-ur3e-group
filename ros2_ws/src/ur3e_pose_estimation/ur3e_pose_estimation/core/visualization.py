"""Pose overlay: detected corners (shared perception overlay), current marker axes, the desired marker
pose drawn where the marker WILL appear when the camera reaches the desired pose (dashed outline +
thin axes; current and desired coincide at convergence), and a text panel with poses, differences,
reprojection error, validity, ambiguity, rate, processing time and image age.

Axis colours: x red, y green, z blue (OpenCV drawFrameAxes). Euler angles are shown for reading only
(conventions.md allows them for display); everything else uses θu.
"""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from ur3e_geometry.transforms import matrix_to_rotvec
from ur3e_perception.core.detection import DetectionFrame, TargetState
from ur3e_perception.core.visualization import draw_frame
from ur3e_pose_estimation.core.desired import DesiredPose, marker_offset, pose_difference
from ur3e_pose_estimation.core.estimator import PoseResult
from ur3e_pose_estimation.core.marker_model import MarkerModel

OK, BAD, WARN, DES, TXT = (0, 210, 0), (80, 80, 255), (0, 190, 255), (255, 80, 230), (240, 240, 240)


def _project(K, D, T, P):
    if np.any((P @ T[:3, :3].T + T[:3, 3])[:, 2] <= 1e-3):
        return None
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    uv, _ = cv2.projectPoints(P.astype(np.float64), rvec, T[:3, 3].reshape(3, 1), K, D)
    return uv.reshape(-1, 2)


def _dashed(img, pts, colour, thick, dash=8):
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        n = max(1, int(np.linalg.norm(b - a) / dash))
        for k in range(0, n, 2):
            p = a + (b - a) * k / n
            q = a + (b - a) * min(k + 1, n) / n
            cv2.line(img, tuple(np.round(p).astype(int)), tuple(np.round(q).astype(int)), colour, thick, cv2.LINE_AA)


def _rpy_deg(R):
    # display only: ZYX (yaw-pitch-roll) of R
    return np.degrees([np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])


def draw_pose(image, frame: DetectionFrame, state: TargetState, res: PoseResult, model: Optional[MarkerModel],
              K, D, desired: Optional[DesiredPose] = None, stats: Optional[dict] = None) -> np.ndarray:
    out = draw_frame(image, frame, state, model.marker_id if model else None, show_latency=False)
    s = max(out.shape[:2]) / 640.0
    th = max(1, int(round(2 * s)))
    L = model.side_m if model else None
    if desired is not None and L:
        uv = _project(K, D, desired.T_camdes_marker, model.outline())
        if uv is not None:
            _dashed(out, uv, DES, th)
            rvec, _ = cv2.Rodrigues(desired.T_camdes_marker[:3, :3])
            cv2.drawFrameAxes(out, K, D, rvec, desired.T_camdes_marker[:3, 3], 0.5 * L, max(1, th - 1))
    T = res.T_cam_marker if res.valid else (res.candidate.T_cam_marker if res.candidate is not None else None)
    if T is not None and L:
        rvec, _ = cv2.Rodrigues(T[:3, :3])
        cv2.drawFrameAxes(out, K, D, rvec, T[:3, 3], 0.75 * L, th + 1 if res.valid else 1)

    lines = []
    status = 'VALID' if res.valid else 'INVALID: ' + ', '.join(res.reasons[:3])
    lines.append((status, OK if res.valid else BAD))
    if res.warnings:
        lines.append(('note: ' + ', '.join(res.warnings), WARN))
    if T is not None:
        t = T[:3, 3]
        label = 'current ' if res.valid else 'rejected'
        lines.append((f'{label} t = [{1e3 * t[0]:7.1f} {1e3 * t[1]:7.1f} {1e3 * t[2]:7.1f}] mm  '
                      f'|thetau| = {np.degrees(np.linalg.norm(matrix_to_rotvec(T[:3, :3]))):5.1f} deg',
                      TXT if res.valid else BAD))
        rpy = _rpy_deg(T[:3, :3])
        lines.append((f'         rpy (display) = [{rpy[0]:6.1f} {rpy[1]:6.1f} {rpy[2]:6.1f}] deg', TXT))
    if desired is not None:
        td = desired.T_camdes_marker[:3, 3]
        lines.append((f'desired  t = [{1e3 * td[0]:7.1f} {1e3 * td[1]:7.1f} {1e3 * td[2]:7.1f}] mm  '
                      f'({desired.method})', DES))
        if res.valid:
            _, dt_m, dr = pose_difference(res.T_cam_marker, desired.T_camdes_marker)
            mo = marker_offset(res.T_cam_marker, desired.T_camdes_marker)
            lines.append((f'diff |t-t*| = {1e3 * mo:6.1f} mm  camera offset = {1e3 * dt_m:6.1f} mm  '
                          f'|dR| = {np.degrees(dr):5.2f} deg', DES))
        else:
            lines.append(('difference: none (no valid pose in this image)', DES))
    if res.candidate is not None:
        amb = res.ambiguity
        amb_txt = ('ambiguous' if amb.ambiguous else 'unique') if amb else '-'
        ratio = f'{amb.ratio:.1f}' if amb and amb.ratio is not None else '-'
        es = f'{res.edge_support:.2f}' if res.edge_support is not None else '-'
        lines.append((f'reproj rms {res.candidate.rms_px:.2f} px  ambiguity {amb_txt} (ratio {ratio}, '
                      f'by {res.chosen_by})  edge {es}', TXT))
    if stats:
        nan = float('nan')
        lines.append((f"{stats.get('rate_hz', nan):5.1f} Hz   processing {stats.get('processing_ms', nan):4.1f} ms"
                      f"   image age {stats.get('age_ms', nan):5.1f} ms   {res.method}", TXT))
    fs = 0.42 * s
    lh = int(17 * s)
    y0 = out.shape[0] - lh * len(lines) - int(6 * s)
    overlay = out.copy()
    cv2.rectangle(overlay, (0, y0 - int(4 * s)), (out.shape[1], out.shape[0]), (20, 20, 20), -1)
    out = cv2.addWeighted(overlay, 0.65, out, 0.35, 0)
    for i, (txt, col) in enumerate(lines):
        cv2.putText(out, txt, (int(6 * s), y0 + lh * i + int(12 * s)), cv2.FONT_HERSHEY_SIMPLEX, fs, col, 1, cv2.LINE_AA)
    return out
