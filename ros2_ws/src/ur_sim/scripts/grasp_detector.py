#!/usr/bin/env python3
"""
grasp_detector.py — Détection YOLO & Localisation 3D RGB-only (RealSense D435)
================================================================================
Conforme au cahier des charges (`Project-3A.pdf` — mode RGB-only par défaut) :
  1. Souscrit à `/camera/camera/color/image_raw` et `/camera/camera/color/camera_info`.
  2. Exécute l'inférence YOLOv8 (`models/best_kaagle_10mars.pt` ou `model_path` ROS param).
  3. Projette le rayon optique corrigé de la distorsion (K, D) dans `base_link` via
     `tf2` (`base_link <- camera_color_optical_frame`) et l'intersecte avec le plan
     table connu `Z = table_z_base` (sans dépendre du capteur de profondeur !).
     Un mode optionnel `use_depth:=true` reste disponible si la profondeur alignée est active.
  4. Publie le point de saisie 3D `geometry_msgs/PointStamped` sur `/shoe_detector/grasp_point_base`.
"""

from __future__ import annotations

import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PointStamped
import tf2_geometry_msgs  # noqa: F401
import message_filters

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    YOLO = None
    ULTRALYTICS_AVAILABLE = False

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))


def _find_project_root() -> str:
    cur = _SCRIPT_DIR
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, "models")) and os.path.isdir(os.path.join(cur, "config")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return os.path.abspath(os.path.join(_SCRIPT_DIR, "../../.."))


_PROJECT_ROOT = os.environ.get("UR3E_PROJECT_ROOT") or _find_project_root()
_DEFAULT_MODEL = os.path.join(_PROJECT_ROOT, "models", "best_kaagle_10mars.pt")

MODEL_PATH      = os.environ.get("YOLO_MODEL_PATH", _DEFAULT_MODEL)
TARGET_CLASS    = "hole"
CONF_THRESHOLD  = 0.5

COLOR_TOPIC     = "/camera/camera/color/image_raw"
DEPTH_TOPIC     = "/camera/camera/aligned_depth_to_color/image_raw"
CAMINFO_TOPIC   = "/camera/camera/color/camera_info"
GRASP_PUB_TOPIC = "/shoe_detector/grasp_point_base"

CAMERA_FRAME    = "camera_color_optical_frame"
ROBOT_FRAME     = "base_link"


def grasp_upper_center(x1: float, y1: float, x2: float, y2: float, offset_ratio: float = 0.20):
    cx = float(0.5 * (x1 + x2))
    h = float(y2 - y1)
    cy = float(y1 + h * (0.5 - offset_ratio))
    return cx, cy


def _quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),       2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw),       2.0 * (qy * qz + qx * qw),       1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


class GraspDetector(Node):
    def __init__(self):
        super().__init__("grasp_detector")

        self.declare_parameter("model_path", MODEL_PATH)
        self.declare_parameter("target_class", TARGET_CLASS)
        self.declare_parameter("conf_threshold", CONF_THRESHOLD)
        self.declare_parameter("use_depth", False)
        self.declare_parameter("table_z_base", 0.0)
        self.declare_parameter("show_gui", True)

        self.model_path = self.get_parameter("model_path").get_parameter_value().string_value
        self.target_class = self.get_parameter("target_class").get_parameter_value().string_value
        self.conf_threshold = self.get_parameter("conf_threshold").get_parameter_value().double_value
        self.use_depth = self.get_parameter("use_depth").get_parameter_value().bool_value
        self.table_z_base = self.get_parameter("table_z_base").get_parameter_value().double_value
        self.show_gui = self.get_parameter("show_gui").get_parameter_value().bool_value

        self.bridge = CvBridge()
        self.model = None
        if ULTRALYTICS_AVAILABLE and os.path.isfile(self.model_path):
            self.get_logger().info(f"Loading YOLO model: {self.model_path}")
            self.model = YOLO(self.model_path)
            self.get_logger().info("Model loaded.")
        else:
            self.get_logger().warn(
                f"YOLO unavailable or model missing ({self.model_path}); "
                "place weight file in models/ or set -p model_path:=..."
            )

        self.grasp_pub = self.create_publisher(PointStamped, GRASP_PUB_TOPIC, 10)
        self.fx = self.fy = self.cx = self.cy = None
        self.K = None
        self.dist_coeffs = np.zeros(5, dtype=np.float64)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, CAMINFO_TOPIC, self.camera_info_cb, qos_profile_sensor_data)

        if self.use_depth:
            color_sub = message_filters.Subscriber(self, Image, COLOR_TOPIC)
            depth_sub = message_filters.Subscriber(self, Image, DEPTH_TOPIC)
            self.sync = message_filters.ApproximateTimeSynchronizer([color_sub, depth_sub], queue_size=10, slop=0.1)
            self.sync.registerCallback(self.image_depth_cb)
            self.get_logger().info("GraspDetector ready in RGB-D mode.")
        else:
            self.create_subscription(Image, COLOR_TOPIC, self.image_rgb_cb, qos_profile_sensor_data)
            self.get_logger().info("GraspDetector ready in RGB-only ray-plane mode.")

    def camera_info_cb(self, msg: CameraInfo):
        if self.fx is None and msg.k[0] > 50.0:
            self.fx, self.fy = float(msg.k[0]), float(msg.k[4])
            self.cx, self.cy = float(msg.k[2]), float(msg.k[5])
            self.K = np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]], dtype=np.float64)
            if hasattr(msg, "d") and msg.d:
                d_arr = np.asarray(list(msg.d), dtype=np.float64)
                n_copy = min(5, d_arr.size)
                self.dist_coeffs[:n_copy] = d_arr[:n_copy]
            self.get_logger().info(
                f"Intrinsics: fx={self.fx:.2f} fy={self.fy:.2f} cx={self.cx:.2f} cy={self.cy:.2f}"
            )

    def _pixel_to_ray_cam(self, u: float, v: float) -> np.ndarray:
        if self.K is not None and np.any(np.abs(self.dist_coeffs) > 1e-8):
            pts = np.array([[[u, v]]], dtype=np.float64)
            und = cv2.undistortPoints(pts, self.K, self.dist_coeffs, P=self.K)
            u, v = float(und[0, 0, 0]), float(und[0, 0, 1])
        x = (u - self.cx) / self.fx
        y = (v - self.cy) / self.fy
        ray = np.array([x, y, 1.0], dtype=np.float64)
        return ray / np.linalg.norm(ray)

    def _process_frame(self, color: np.ndarray, stamp, depth: np.ndarray | None = None):
        if self.fx is None or self.model is None:
            return

        results = self.model(color, conf=self.conf_threshold, verbose=False)[0]
        best_box, best_conf = None, 0.0
        for box in results.boxes:
            cls_name = self.model.names[int(box.cls)]
            conf = float(box.conf)
            if cls_name == self.target_class and conf > best_conf:
                best_conf = conf
                best_box = box.xyxy[0].cpu().numpy()

        vis = color.copy()
        if best_box is None:
            if self.show_gui:
                cv2.putText(vis, f"No '{self.target_class}' detected", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                cv2.imshow("Grasp Detector", vis)
                cv2.waitKey(1)
            return

        x1, y1, x2, y2 = map(float, best_box)
        gx_f, gy_f = grasp_upper_center(x1, y1, x2, y2)
        gx, gy = int(round(gx_f)), int(round(gy_f))

        pt_base = None
        X = Y = Z = 0.0
        if depth is not None:
            h_d, w_d = depth.shape[:2]
            if not (0 <= gx < w_d and 0 <= gy < h_d):
                return
            depth_m = float(depth[gy, gx]) / 1000.0
            if depth_m <= 0.05 or np.isnan(depth_m):
                return
            ray = self._pixel_to_ray_cam(gx_f, gy_f)
            X, Y, Z = (ray * (depth_m / ray[2])).tolist()
            pt = PointStamped()
            pt.header.frame_id = CAMERA_FRAME
            pt.header.stamp = stamp
            pt.point.x, pt.point.y, pt.point.z = X, Y, Z
            try:
                pt_base = self.tf_buffer.transform(pt, ROBOT_FRAME, timeout=Duration(seconds=0.5))
            except Exception as exc:
                self.get_logger().error(f"TF transform failed: {exc}")
                return
        else:
            # Mode RGB-only : intersection rayon optique caméra -> plan table Z = self.table_z_base
            try:
                tf_bc = self.tf_buffer.lookup_transform(ROBOT_FRAME, CAMERA_FRAME, stamp, timeout=Duration(seconds=0.5))
            except Exception:
                try:
                    tf_bc = self.tf_buffer.lookup_transform(ROBOT_FRAME, CAMERA_FRAME, rclpy.time.Time(), timeout=Duration(seconds=0.5))
                except Exception as exc:
                    self.get_logger().error(f"TF lookup failed ({ROBOT_FRAME} <- {CAMERA_FRAME}): {exc}")
                    return

            tr = tf_bc.transform.translation
            rot = tf_bc.transform.rotation
            p_cam = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
            R_bc = _quat_to_rot_matrix(rot.x, rot.y, rot.z, rot.w)
            r_cam = self._pixel_to_ray_cam(gx_f, gy_f)
            d_base = R_bc @ r_cam
            if abs(float(d_base[2])) < 1e-3:
                return
            t_hit = (self.table_z_base - float(p_cam[2])) / float(d_base[2])
            if t_hit < 0.05 or t_hit > 3.0:
                return
            p_hit_base = p_cam + t_hit * d_base
            X, Y, Z = (t_hit * r_cam).tolist()

            pt_base = PointStamped()
            pt_base.header.frame_id = ROBOT_FRAME
            pt_base.header.stamp = stamp
            pt_base.point.x = float(p_hit_base[0])
            pt_base.point.y = float(p_hit_base[1])
            pt_base.point.z = float(p_hit_base[2])

        self.grasp_pub.publish(pt_base)
        bx, by, bz = pt_base.point.x, pt_base.point.y, pt_base.point.z
        self.get_logger().info(
            f"[{self.target_class} @ {best_conf:.2f}] px=({gx_f:.1f},{gy_f:.1f}) "
            f"cam=({X:+.3f},{Y:+.3f},{Z:+.3f}) base=({bx:+.3f},{by:+.3f},{bz:+.3f}) m"
        )

        if self.show_gui:
            cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), (255, 100, 0), 2)
            cv2.circle(vis, (gx, gy), 10, (0, 0, 255), -1)
            cv2.circle(vis, (gx, gy), 14, (255, 255, 255), 2)
            cv2.putText(vis, f"base=({bx:+.3f},{by:+.3f},{bz:+.3f})m", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.imshow("Grasp Detector", vis)
            cv2.waitKey(1)

    def image_rgb_cb(self, color_msg: Image):
        color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        self._process_frame(color, color_msg.header.stamp, depth=None)

    def image_depth_cb(self, color_msg: Image, depth_msg: Image):
        color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        self._process_frame(color, color_msg.header.stamp, depth=depth)


def main():
    rclpy.init()
    node = GraspDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
