"""Cube twin pose: the cube centre is half an edge behind the marker face."""
import numpy as np
import pytest

from ur3e_control.core.scene_objects import aruco_cells, cube_pose_in_base


def test_cube_centre_behind_marker():
    T_base_cam = np.eye(4); T_base_cam[:3, 3] = [0.1, 0.2, 0.5]
    T_cam_marker = np.eye(4); T_cam_marker[:3, :3] = np.diag([1, -1, -1]); T_cam_marker[:3, 3] = [0, 0, 0.3]
    T = cube_pose_in_base(T_base_cam, T_cam_marker, 0.05)
    assert np.allclose(T[:3, 3], [0.1, 0.2, 0.5 + 0.3 + 0.025])     # marker z faces the camera: centre further away
    assert np.allclose(T[:3, :3], T_cam_marker[:3, :3])
    with pytest.raises(ValueError):
        cube_pose_in_base(T_base_cam, T_cam_marker, 0.0)



def test_aruco_cells_id0_4x4():
    centres, black, cell = aruco_cells(0, 'DICT_4X4_50', 0.035)
    assert len(centres) == 36 and cell == pytest.approx(0.035 / 6)
    border = (np.abs(centres) > 0.035 / 2 - cell).any(axis=1)
    assert black[border].all() and border.sum() == 20          # 1-cell black border all around
    assert 0 < (~black[~border]).sum() < 16                     # inner 4x4 bits: a mix of black and white
    assert centres[0] == pytest.approx([-0.035 / 2 + cell / 2, 0.035 / 2 - cell / 2])   # image top-left = (-x, +y)
