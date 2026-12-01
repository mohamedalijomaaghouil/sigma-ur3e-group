"""Attach the tool (2FG7 meshes + D435 box at OUR hand-eye pose) to tool0 in MoveIt's planning scene, then check the
current robot state for self-collision. One-shot: exits when done (re-run if move_group restarts).

Uses /apply_planning_scene and /check_state_validity (move_group from ur_moveit_config, URDF + SRDF).
Never moves the robot.
"""
from __future__ import annotations

import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

import ur3e_control.core.ur3e_kinematics as K
from ur3e_control.core.tool_collision import tool_parts

GROUP = 'ur_manipulator'
TOOL_ID = 'ur3e_tool'
TOUCH_LINKS = ['wrist_3_link', 'flange', 'tool0']


def matrix_to_pose(T: np.ndarray) -> Pose:
    from ur3e_geometry.transforms import matrix_to_quat
    q = matrix_to_quat(T[:3, :3])                     # (x, y, z, w)
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
    return p


def build_attached_tool(parts) -> AttachedCollisionObject:
    co = CollisionObject(id=TOOL_ID, operation=CollisionObject.ADD)
    co.header.frame_id = 'tool0'
    for p in parts:
        if p['kind'] == 'mesh':
            m = Mesh(vertices=[Point(x=float(a), y=float(b), z=float(c)) for a, b, c in p['vertices']],
                     triangles=[MeshTriangle(vertex_indices=[int(i) for i in t]) for t in p['triangles']])
            co.meshes.append(m)
            co.mesh_poses.append(matrix_to_pose(p['T_tool0_part']))
        else:
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in p['size']]))
            co.primitive_poses.append(matrix_to_pose(p['T_tool0_part']))
    return AttachedCollisionObject(link_name='tool0', object=co, touch_links=TOUCH_LINKS)


def main(args=None):
    rclpy.init(args=args)
    node = Node('tool_collision_model')
    log = node.get_logger()
    src = K.load_calibration(*K.installed_calibration_paths())
    from ament_index_python.packages import get_package_share_directory
    mesh_dir = f"{get_package_share_directory('ur3e_control')}/meshes/onrobot_2fg7"
    parts = tool_parts(K.R_TOOL0_CAM_CALIB, K.T_TOOL0_CAM_CALIB, mesh_dir)
    log.info(f"tool parts: {[p['name'] for p in parts]} (hand-eye: {src['handeye']})")

    S = {'js': None}
    node.create_subscription(JointState, '/joint_states', lambda m: S.__setitem__('js', m), 10)
    apply_cli = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    valid_cli = node.create_client(GetStateValidity, '/check_state_validity')
    t0 = time.time()
    while rclpy.ok() and not (apply_cli.service_is_ready() and valid_cli.service_is_ready() and S['js'] is not None):
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > 90:
            log.error('move_group services or /joint_states not available after 90 s')
            sys.exit(1)

    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [build_attached_tool(parts)]
    fut = apply_cli.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    if fut.result() is None or not fut.result().success:
        log.error('apply_planning_scene failed')
        sys.exit(1)
    log.info(f'tool attached to tool0 as "{TOOL_ID}" (touch links {TOUCH_LINKS})')

    req = GetStateValidity.Request(group_name=GROUP, robot_state=RobotState(joint_state=S['js'], is_diff=True))
    fut = valid_cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    r = fut.result()
    if r is None:
        log.error('check_state_validity did not answer')
        sys.exit(1)
    contacts = sorted({f'{c.contact_body_1}-{c.contact_body_2}' for c in r.contacts})
    (log.info if r.valid else log.warn)(f'current state: {"VALID (no self-collision)" if r.valid else "IN COLLISION " + str(contacts)}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
