#!/usr/bin/env python3
"""
ur3e_ros_bridge.py — Pont ROS 2 Jazzy Unifié (UR3e + Caméra RealSense + ros2_control)
======================================================================================
Centralise la communication ROS 2 pour les contrôleurs UR3e et la perception :
  - Souscription `/joint_states`, `/camera/camera/color/image_raw` et `/camera/camera/color/camera_info`
    (avec correction du bug `QOS_SENSOR_AVAILABLE` et lecture complète de `K` + `D` distorsion).
  - Publication de trajectoires (`scaled_joint_trajectory_controller`, `joint_trajectory_controller`)
    et de vitesses articulaires à 100 Hz (`/forward_velocity_controller/commands`).
  - Commutation synchrone / sécurisée des contrôleurs `ros2_control` via `/controller_manager/switch_controller`
    (attente bornée de confirmation avant envoi de commandes pour éviter les trames perdues).
"""

from __future__ import annotations

import threading
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np

try:
    from .ur3e_kinematics import UR3E_JOINT_NAMES
except ImportError:
    from ur3e_kinematics import UR3E_JOINT_NAMES

ROS2_AVAILABLE = False
SwitchController = None
CONTROLLER_SWITCH_AVAILABLE = False
CV_BRIDGE_AVAILABLE = False
Float64MultiArray = None

try:
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from std_msgs.msg import Float64MultiArray as _Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    Float64MultiArray = _Float64MultiArray
    ROS2_AVAILABLE = True
except Exception:
    Node = object  # type: ignore
    qos_profile_sensor_data = 10  # type: ignore

if ROS2_AVAILABLE:
    try:
        from controller_manager_msgs.srv import SwitchController as _SwitchController
        SwitchController = _SwitchController
        CONTROLLER_SWITCH_AVAILABLE = True
    except ImportError:
        SwitchController = None
        CONTROLLER_SWITCH_AVAILABLE = False

    try:
        from cv_bridge import CvBridge
        CV_BRIDGE_AVAILABLE = True
    except ImportError:
        CV_BRIDGE_AVAILABLE = False


class UR3eStudioRosNode(Node):  # type: ignore[misc]
    """Nœud ROS 2 Jazzy pour la réception d'état, flux caméra+CameraInfo et commande du bras UR3e."""

    def __init__(self):
        if not ROS2_AVAILABLE:
            raise RuntimeError("ROS 2 (rclpy) non disponible dans cet environnement Python.")
        super().__init__("ur3e_robot_studio_node")

        self._state_lock = threading.Lock()
        self.actual_ur_positions = {name: 0.0 for name in UR3E_JOINT_NAMES}
        self.has_received_joints: bool = False
        self.joint_update_count: int = 0
        self.last_joint_time: float = time.time()
        self.joint_frequency: float = 0.0

        self.latest_cv_image: Optional[np.ndarray] = None
        self.image_update_count: int = 0
        self.last_image_time: float = time.time()
        self.camera_fps: float = 0.0
        self.current_image_topic: str = "/camera/camera/color/image_raw"

        # Intrinsèques complètes (fx, fy, cx, cy, width, height, dist_coeffs_tuple)
        self.latest_camera_intrinsics: Optional[
            Tuple[float, float, float, float, int, int, Tuple[float, ...]]
        ] = None

        self.sub_joint_states = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )

        self.bridge = CvBridge() if CV_BRIDGE_AVAILABLE else None
        self.sub_image = None
        self._subscribe_camera(self.current_image_topic)

        self.sub_cam_info = self.create_subscription(
            CameraInfo,
            "/camera/camera/color/camera_info",
            self._camera_info_callback,
            qos_profile_sensor_data,
        )

        self.pub_scaled_traj = self.create_publisher(
            JointTrajectory, "/scaled_joint_trajectory_controller/joint_trajectory", 10
        )
        self.pub_direct_traj = self.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10
        )
        self.pub_forward_velocity = self.create_publisher(
            Float64MultiArray, "/forward_velocity_controller/commands", 10
        )

        if CONTROLLER_SWITCH_AVAILABLE and SwitchController is not None:
            self.cli_switch_controller = self.create_client(
                SwitchController, "/controller_manager/switch_controller"
            )
        else:
            self.cli_switch_controller = None

        self.active_controller: str = "scaled_joint_trajectory_controller"
        self.is_velocity_mode_active: bool = False
        self._switch_lock = threading.Lock()

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        try:
            k = list(msg.k)
            if len(k) >= 9 and k[0] > 50.0 and k[4] > 50.0:
                d_vals = tuple(float(v) for v in (list(msg.d)[:5] if hasattr(msg, "d") and msg.d else []))
                if len(d_vals) < 5:
                    d_vals = d_vals + (0.0,) * (5 - len(d_vals))
                self.latest_camera_intrinsics = (
                    float(k[0]),
                    float(k[4]),
                    float(k[2]),
                    float(k[5]),
                    int(msg.width),
                    int(msg.height),
                    d_vals,
                )
        except Exception:
            pass

    def _subscribe_camera(self, topic_name: str) -> None:
        if self.sub_image is not None:
            self.destroy_subscription(self.sub_image)
        self.current_image_topic = topic_name.strip()
        self.get_logger().info(f"Abonnement au flux caméra : {self.current_image_topic}")
        self.sub_image = self.create_subscription(
            Image, self.current_image_topic, self._image_callback, qos_profile_sensor_data
        )

    def _joint_state_callback(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        updated = False
        with self._state_lock:
            for j_name in UR3E_JOINT_NAMES:
                if j_name in name_to_pos:
                    self.actual_ur_positions[j_name] = float(name_to_pos[j_name])
                    updated = True
        if updated:
            self.has_received_joints = True
            self.joint_update_count += 1
            now = time.time()
            dt = now - self.last_joint_time
            if dt >= 1.0:
                self.joint_frequency = self.joint_update_count / dt
                self.joint_update_count = 0
                self.last_joint_time = now

    def _image_callback(self, msg: Image) -> None:
        try:
            if self.bridge:
                if msg.encoding in ["mono8", "8UC1", "y8"]:
                    gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
                    cv_img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                else:
                    cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            else:
                np_arr = np.frombuffer(msg.data, dtype=np.uint8)
                if msg.encoding in ["bgr8", "rgb8"]:
                    cv_img = np_arr.reshape((msg.height, msg.width, 3))
                    if msg.encoding == "rgb8":
                        cv_img = cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR)
                elif msg.encoding in ["mono8", "8UC1", "y8"]:
                    cv_img = cv2.cvtColor(np_arr.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
                else:
                    return
            self.latest_cv_image = cv_img
            self.image_update_count += 1
            now = time.time()
            dt = now - self.last_image_time
            if dt >= 1.0:
                self.camera_fps = self.image_update_count / dt
                self.image_update_count = 0
                self.last_image_time = now
        except Exception as exc:
            self.get_logger().debug(f"Error decoding ROS image: {exc}")

    def send_joint_trajectory(
        self,
        target_positions_rad: List[float],
        duration_sec: float,
        target_velocities_rad_s: Optional[List[float]] = None,
    ) -> bool:
        traj = JointTrajectory()
        traj.joint_names = UR3E_JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in target_positions_rad]
        if target_velocities_rad_s is not None and len(target_velocities_rad_s) == 6:
            point.velocities = [float(v) for v in target_velocities_rad_s]
        else:
            point.velocities = [0.0] * 6
        point.accelerations = [0.0] * 6

        dur = Duration()
        dur.sec = int(duration_sec)
        dur.nanosec = int((duration_sec - int(duration_sec)) * 1e9)
        point.time_from_start = dur
        traj.points.append(point)

        self.pub_scaled_traj.publish(traj)
        self.pub_direct_traj.publish(traj)
        return True

    def send_multi_waypoint_trajectory(
        self,
        waypoints_rad: List[List[float]],
        total_duration_sec: float,
    ) -> bool:
        if not waypoints_rad:
            return False
        if len(waypoints_rad) == 1:
            return self.send_joint_trajectory(waypoints_rad[0], total_duration_sec)

        traj = JointTrajectory()
        traj.joint_names = UR3E_JOINT_NAMES
        n = len(waypoints_rad)
        for idx, wp in enumerate(waypoints_rad, start=1):
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in wp]
            pt.velocities = [0.0] * 6
            pt.accelerations = [0.0] * 6
            t_k = max(0.05, float(total_duration_sec) * (float(idx) / float(n)))
            dur = Duration()
            dur.sec = int(t_k)
            dur.nanosec = int((t_k - int(t_k)) * 1e9)
            pt.time_from_start = dur
            traj.points.append(pt)

        self.pub_scaled_traj.publish(traj)
        self.pub_direct_traj.publish(traj)
        return True

    def send_joint_velocities(self, velocities_rad_s: List[float]) -> bool:
        msg = Float64MultiArray()
        msg.data = [float(v) for v in velocities_rad_s]
        self.pub_forward_velocity.publish(msg)
        return True

    def _switch_controllers(
        self,
        activate: List[str],
        deactivate: List[str],
        target_vel_flag: bool,
        wait_timeout_s: float = 0.8,
    ) -> bool:
        with self._switch_lock:
            if not self.cli_switch_controller or not self.cli_switch_controller.service_is_ready():
                if not target_vel_flag:
                    self.is_velocity_mode_active = False
                    self.active_controller = activate[0]
                return False

            req = SwitchController.Request()
            req.activate_controllers = list(activate)
            req.deactivate_controllers = list(deactivate)
            req.strictness = SwitchController.Request.BEST_EFFORT

            done_evt = threading.Event()
            success_flag = [False]
            future = self.cli_switch_controller.call_async(req)

            def _done_cb(fut):
                try:
                    res = fut.result()
                    if res and res.ok:
                        self.active_controller = activate[0]
                        self.is_velocity_mode_active = target_vel_flag
                        success_flag[0] = True
                        self.get_logger().info(f"✔ [ros2_control] Contrôleur actif : {activate[0]}")
                    else:
                        self.get_logger().warn(f"⚠️ [ros2_control] Bascule vers {activate[0]} refusée")
                except Exception as exc:
                    self.get_logger().error(f"Erreur SwitchController: {exc}")
                finally:
                    done_evt.set()

            future.add_done_callback(_done_cb)
            if wait_timeout_s > 0.0:
                done_evt.wait(timeout=wait_timeout_s)
                return success_flag[0]
            return True

    def switch_to_velocity_control(self, wait_timeout_s: float = 0.8) -> bool:
        return self._switch_controllers(
            ["forward_velocity_controller"],
            ["scaled_joint_trajectory_controller"],
            target_vel_flag=True,
            wait_timeout_s=wait_timeout_s,
        )

    def switch_to_trajectory_control(self, wait_timeout_s: float = 0.8) -> bool:
        self.send_joint_velocities([0.0] * 6)
        return self._switch_controllers(
            ["scaled_joint_trajectory_controller"],
            ["forward_velocity_controller"],
            target_vel_flag=False,
            wait_timeout_s=wait_timeout_s,
        )

    def send_emergency_stop(self) -> None:
        if self.is_velocity_mode_active:
            self.send_joint_velocities([0.0] * 6)
            self.switch_to_trajectory_control(wait_timeout_s=0.4)
        with self._state_lock:
            current_rad = [self.actual_ur_positions[name] for name in UR3E_JOINT_NAMES]
        self.send_joint_trajectory(current_rad, duration_sec=0.2)
        self.get_logger().warn("🛑 ARRÊT D'URGENCE LOGICIEL ENVOYÉ !")
