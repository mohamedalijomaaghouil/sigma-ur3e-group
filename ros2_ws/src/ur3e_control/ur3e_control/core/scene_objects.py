"""Scene objects for MoveIt (pure, unit-tested): the cube twin.

The ArUco marker is centred on one face of the cube; its z axis points out of the face (towards the camera). The cube
centre is therefore half an edge behind the marker: T_base_cube = T_base_cam · T_cam_marker · Trans(0, 0, -edge/2).
"""
from __future__ import annotations

import numpy as np


def cube_pose_in_base(T_base_cam: np.ndarray, T_cam_marker: np.ndarray, edge_m: float) -> np.ndarray:
    if not edge_m > 0:
        raise ValueError('cube edge must be > 0')
    T_marker_cube = np.eye(4)
    T_marker_cube[2, 3] = -edge_m / 2.0
    return np.asarray(T_base_cam, float) @ np.asarray(T_cam_marker, float) @ T_marker_cube


def aruco_cells(marker_id: int = 0, dictionary: str = 'DICT_4X4_50', side_m: float = 0.035):
    """Cells of the ArUco pattern in the MARKER frame (OpenCV convention: x right, y up, z out of the face).

    Returns (centres Nx2 [m], black N bool, cell size [m]) for the full grid incl. the 1-cell black border
    (e.g. 6 x 6 for a 4x4 dictionary). Row 0 of the OpenCV image is the top edge (+y).
    """
    import cv2
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    n = d.markerSize + 2
    img = cv2.aruco.generateImageMarker(d, marker_id, n)
    cell, h = side_m / n, side_m / 2.0
    rows, cols = np.mgrid[0:n, 0:n]
    centres = np.stack([-h + (cols.ravel() + 0.5) * cell, h - (rows.ravel() + 0.5) * cell], axis=1)
    return centres, img.ravel() < 128, cell
