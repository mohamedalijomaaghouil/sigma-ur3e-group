"""Tool collision geometry: gripper meshes (datasheet cross-check) and D435 box placed by the hand-eye pose."""
import numpy as np
import pytest

from ur3e_control.core.tool_collision import D435_BOX_SIZE, d435_box_in_optical, load_stl, tool_parts


def test_gripper_body_mesh_matches_datasheet():
    v, tri = load_stl(__import__('ur3e_control.core.tool_collision', fromlist=['MESH_DIR']).MESH_DIR / 'base_link.stl')
    size = (v.max(0) - v.min(0)) * 1e3
    assert size[0] == pytest.approx(90.0, abs=0.5) and size[1] == pytest.approx(71.0, abs=0.5)   # datasheet W x D
    assert v[:, 2].min() == pytest.approx(0.0, abs=1e-4)                     # mounting face at tool0 z = 0
    assert tri.shape[1] == 3 and tri.max() < len(v)


def test_d435_box_in_optical_frame():
    T = d435_box_in_optical()
    assert np.allclose(T[:3, 3], [0.0325, 0.0, 0.0], atol=1e-9)              # 15 + 17.5 mm along optical x
    # box axes: link x (thickness) = optical z, link y (width 90 mm) = -optical x
    assert np.allclose(T[:3, 0], [0, 0, 1]) and np.allclose(T[:3, 1], [-1, 0, 0])
    assert D435_BOX_SIZE[1] == 0.090


def test_tool_parts_place_camera_with_handeye():
    R, t = np.eye(3), np.array([-0.0283, 0.0656, 0.0201])
    parts = {p['name']: p for p in tool_parts(R, t)}
    assert set(parts) == {'gripper_base_link', 'gripper_left_finger_link', 'gripper_right_finger_link', 'camera_d435'}
    assert np.allclose(parts['camera_d435']['T_tool0_part'][:3, 3], t + [0.0325, 0, 0])
    assert all(np.allclose(parts[n]['T_tool0_part'], np.eye(4)) for n in parts if n.startswith('gripper'))
