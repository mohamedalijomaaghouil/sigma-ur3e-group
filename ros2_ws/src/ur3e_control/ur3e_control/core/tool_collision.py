"""Collision geometry of the tool on the UR3e flange (pure, unit-tested, no ROS).

The UR model (ur_description + ur_moveit_config SRDF) has no tool. We attach to `tool0`:
- the OnRobot 2FG7 gripper: real meshes (meshes/onrobot_2fg7, see PROVENANCE.md), mesh frame = tool0
  (fingers open along x = camera long side, body along +z; user 01/12/2026);
- the RealSense D435: the collision box of realsense2_description (_d435.urdf.xacro), placed with OUR hand-eye
  calibration T_tool0_cam (cam = camera_color_optical_frame).
Each part: dict(name, kind 'mesh' | 'box', T_tool0_part 4x4, size (box, m) or vertices/triangles (mesh, m)).
"""
from __future__ import annotations

import struct
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

MESH_DIR = Path(__file__).resolve().parents[2] / 'meshes' / 'onrobot_2fg7'
GRIPPER_MESHES = ('base_link.stl', 'left_finger_link.stl', 'right_finger_link.stl')

# realsense2_description/urdf/_d435.urdf.xacro (camera_link frame: x forward, y left, z up)
D435_BOX_SIZE = (0.02505, 0.090, 0.025)        # depth (thickness), width, height [m]
D435_BOX_IN_LINK = (0.0, -0.0175, 0.0)         # collision origin in camera_link
D435_COLOR_IN_LINK = (0.0, 0.015, 0.0)         # camera_color_frame in camera_link
# camera_color_optical_frame in camera_color_frame: rpy (-pi/2, 0, -pi/2) -> optical x = -y_link, y = -z_link, z = x_link
R_COLOR_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def load_stl(path, scale: float = 0.001) -> Tuple[np.ndarray, np.ndarray]:
    """Binary or ASCII STL -> (vertices Nx3 [m], triangles Mx3 int), duplicate vertices merged."""
    b = Path(path).read_bytes()
    if b[:5] == b'solid' and b'facet' in b[:512]:
        v = np.array([[float(x) for x in ln.split()[1:4]] for ln in b.decode(errors='ignore').splitlines()
                      if ln.strip().startswith('vertex')], float)
    else:
        n = struct.unpack('<I', b[80:84])[0]
        rec = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        v = rec['v'].reshape(-1, 3).astype(float)
    v = v * scale
    uniq, inv = np.unique(np.round(v, 9), axis=0, return_inverse=True)
    return uniq, inv.reshape(-1, 3).astype(np.int64)


def _T(R=None, t=(0.0, 0.0, 0.0)) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def d435_box_in_optical() -> np.ndarray:
    """Pose of the D435 collision box in camera_color_optical_frame."""
    T_link_box = _T(t=D435_BOX_IN_LINK)
    T_link_optical = _T(t=D435_COLOR_IN_LINK) @ _T(R=R_COLOR_OPTICAL)
    return np.linalg.inv(T_link_optical) @ T_link_box


def tool_parts(R_tool0_cam: np.ndarray, t_tool0_cam: np.ndarray, mesh_dir=MESH_DIR) -> List[Dict]:
    parts = []
    for f in GRIPPER_MESHES:
        v, tri = load_stl(Path(mesh_dir) / f)
        parts.append(dict(name=f'gripper_{Path(f).stem}', kind='mesh', T_tool0_part=np.eye(4), vertices=v, triangles=tri))
    T_tool0_cam = _T(R=np.asarray(R_tool0_cam, float), t=np.asarray(t_tool0_cam, float))
    parts.append(dict(name='camera_d435', kind='box', T_tool0_part=T_tool0_cam @ d435_box_in_optical(),
                      size=D435_BOX_SIZE))
    return parts
