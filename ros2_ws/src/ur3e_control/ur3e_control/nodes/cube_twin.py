"""Cube digital twin: places the cube in MoveIt's planning scene (shown in RViz, and an obstacle for the collision
check) from the ArUco marker pose and the robot joints (our kinematics + hand-eye). Keeps the last seen pose while the
marker is hidden; removes the cube on exit. Never moves the robot.

Subscribes /perception/aruco/marker_pose (camera_color_optical_frame), /joint_states. Publishes /planning_scene (diffs)
and /cube_twin/markers (RViz only: the real ArUco pattern on the face, white face around it; no collision effect).
Parameter cube_edge_m: cube edge [m] (measured 45 mm, 01/12/2026).
"""
from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

import ur3e_control.core.ur3e_kinematics as K
from ur3e_control.core.scene_objects import aruco_cells, cube_pose_in_base
from ur3e_control.nodes.tool_collision_model import matrix_to_pose
from ur3e_geometry.transforms import quat_to_matrix

CUBE_ID = 'cube_twin'


class CubeTwin(Node):
    def __init__(self):
        super().__init__('cube_twin')
        self.declare_parameter('cube_edge_m', 0.045)   # measured 01/12/2026
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('marker_side_m', 0.035)
        self.declare_parameter('marker_id', 0)
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.cells = aruco_cells(int(self.get_parameter('marker_id').value), str(self.get_parameter('dictionary').value),
                                 float(self.get_parameter('marker_side_m').value))
        self.T_base_marker = None
        self.pub_vis = self.create_publisher(MarkerArray, '/cube_twin/markers', 10)
        K.load_calibration(*K.installed_calibration_paths())
        self.q, self.T_base_cube, self.dirty, self.n = None, None, False, 0
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(PoseStamped, '/perception/aruco/marker_pose', self.on_pose, 10)
        self.pub = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.publish)
        self.get_logger().info(f"cube twin: edge {1e3 * self.edge():.0f} mm, frame base_link")

    def edge(self):
        return float(self.get_parameter('cube_edge_m').value)

    def on_joints(self, m):
        pos = dict(zip(m.name, m.position))
        if all(n in pos for n in K.UR3E_JOINT_NAMES):
            self.q = [float(pos[n]) for n in K.UR3E_JOINT_NAMES]

    def on_pose(self, m):
        if self.q is None:
            return
        p, o = m.pose.position, m.pose.orientation
        T_cam_marker = np.eye(4)
        T_cam_marker[:3, :3], T_cam_marker[:3, 3] = quat_to_matrix([o.x, o.y, o.z, o.w]), [p.x, p.y, p.z]
        pos, R, _, _ = K.compute_ur3e_fk_base_link(self.q)
        T_base_cam = np.eye(4)
        T_base_cam[:3, :3], T_base_cam[:3, 3] = R @ K.R_TOOL0_CAM_CALIB, pos + R @ K.T_TOOL0_CAM_CALIB
        self.T_base_cube, self.dirty = cube_pose_in_base(T_base_cam, T_cam_marker, self.edge()), True
        self.T_base_marker = T_base_cam @ T_cam_marker

    def scene(self, operation):
        co = CollisionObject(id=CUBE_ID, operation=operation)
        co.header.frame_id = 'base_link'
        if operation == CollisionObject.ADD:
            e = self.edge()
            co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[e, e, e])]
            co.primitive_poses = [matrix_to_pose(self.T_base_cube)]
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [co]
        col = ObjectColor(id=CUBE_ID)
        col.color.r, col.color.g, col.color.b, col.color.a = 0.93, 0.92, 0.88, 1.0     # off-white, like the real cube
        ps.object_colors = [col]
        return ps

    def markers(self, action=Marker.ADD):
        """White face + ArUco cells (CUBE_LIST, one colour per cell), in the marker frame placed in base_link."""
        out = MarkerArray()
        face = Marker(ns='cube_twin', id=0, type=Marker.CUBE, action=action)
        cells = Marker(ns='cube_twin', id=1, type=Marker.CUBE_LIST, action=action)
        for m in (face, cells):
            m.header.frame_id = 'base_link'
            m.header.stamp = self.get_clock().now().to_msg()
            if action == Marker.ADD:
                m.pose = matrix_to_pose(self.T_base_marker)
        if action == Marker.ADD:
            e = self.edge()
            face.scale.x, face.scale.y, face.scale.z = e * 0.999, e * 0.999, 0.0006
            face.pose = matrix_to_pose(self.T_base_marker @ _trans(0, 0, 0.0004))
            face.color = ColorRGBA(r=0.95, g=0.95, b=0.95, a=1.0)
            centres, black, cell = self.cells
            cells.scale.x, cells.scale.y, cells.scale.z = cell, cell, 0.0008
            cells.pose = matrix_to_pose(self.T_base_marker @ _trans(0, 0, 0.0009))
            cells.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in centres]
            cells.colors = [ColorRGBA(r=0.02, g=0.02, b=0.02, a=1.0) if b else ColorRGBA(r=0.97, g=0.97, b=0.97, a=1.0)
                            for b in black]
        out.markers = [face, cells]
        return out

    def publish(self):
        if self.dirty and self.T_base_cube is not None:
            self.pub.publish(self.scene(CollisionObject.ADD))
            self.pub_vis.publish(self.markers())
            self.dirty, self.n = False, self.n + 1
            if self.n == 1:
                t = self.T_base_cube[:3, 3]
                self.get_logger().info(f'cube twin in the scene at base_link ({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) m')

    def remove(self):
        self.pub.publish(self.scene(CollisionObject.REMOVE))
        self.pub_vis.publish(self.markers(Marker.DELETE))


def _trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def main(args=None):
    rclpy.init(args=args)
    node = CubeTwin()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.remove()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
