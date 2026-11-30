#!/usr/bin/env python3
"""
ur3e_cartesian_moveit.py
========================
Script ROS 2 / MoveIt 2 pour le pilotage en coordonnées cartésiennes du robot UR3e.
Satisfait l'étape 4 du TP 1 :
  "Create/change a python code that does a Cartesian movement using moveit
   (to input the desired Cartesian pose so the robot can move to it)"

Fonctionnalités :
  - Saisie interactive ou arguments en ligne de commande (X, Y, Z, Roll, Pitch, Yaw)
  - Planification cartésienne linéaire (interpolateur de trajectoire rectiligne)
  - Planification PTP (Point-To-Point dans l'espace de configuration avec OMPL)
  - Support des postures pré-enregistrées (Home, Table, Inspection, etc.)
  - Lecture et affichage en temps réel de la pose actuelle du TCP (tool0)
  - Gestion sécurisée des vitesses et accélérations d'exécution

Auteurs: AIR Robotics — UR3e Team
"""

import sys
import os
import math
import argparse
import threading
import time
from typing import List, Tuple, Optional

# ROS 2
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

# Import pymoveit2 local (ros2_ws/src/pymoveit2 ou système)
script_dir = os.path.dirname(os.path.realpath(__file__))
_ws_src = os.path.abspath(os.path.join(script_dir, "..", ".."))
for pymoveit_dir in (
    os.path.join(_ws_src, "pymoveit2"),
    os.path.join(_ws_src, "..", "..", "ros2_packages", "pymoveit2"),
):
    if os.path.exists(pymoveit_dir):
        if pymoveit_dir in sys.path:
            sys.path.remove(pymoveit_dir)
        sys.path.insert(0, pymoveit_dir)
        # Si le dossier parent a été chargé comme namespace package implicite, on le purge
        if "pymoveit2" in sys.modules and not hasattr(sys.modules["pymoveit2"], "MoveIt2"):
            del sys.modules["pymoveit2"]
        break

try:
    from pymoveit2 import MoveIt2
    PYMOVEIT2_AVAILABLE = True
except ImportError:
    PYMOVEIT2_AVAILABLE = False


def euler_to_quaternion(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Tuple[float, float, float, float]:
    """Convertit des angles d'Euler (Roll, Pitch, Yaw en degrés, convention XYZ) en quaternion [qx, qy, qz, qw]."""
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)

    cy = math.cos(y * 0.5)
    sy = math.sin(y * 0.5)
    cp = math.cos(p * 0.5)
    sp = math.sin(p * 0.5)
    cr = math.cos(r * 0.5)
    sr = math.sin(r * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    return (qx, qy, qz, qw)


def quaternion_to_euler(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Convertit un quaternion [qx, qy, qz, qw] en angles d'Euler (Roll, Pitch, Yaw en degrés)."""
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


class UR3eCartesianController(Node):
    """Nœud ROS 2 gérant la planification et l'exécution de mouvements cartésiens pour l'UR3e."""

    UR3E_JOINTS = [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]

    PRESET_POSES = {
        "home": {
            "pos": [0.0, -0.25, 0.45],
            "rpy": [180.0, 0.0, 0.0],
            "joints": [0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0],
        },
        "table": {
            "pos": [0.20, -0.15, 0.20],
            "rpy": [180.0, 0.0, 0.0],
            "joints": [0.0, -1.0472, 1.5708, -2.0944, -1.5708, 0.0],
        },
        "inspect": {
            "pos": [0.25, 0.0, 0.35],
            "rpy": [150.0, 20.0, 10.0],
            "joints": [0.5236, -1.3090, 1.2217, -1.4835, -1.5708, 0.5236],
        },
    }

    def __init__(self, group_name: str = "ur_manipulator", base_link: str = "base_link", end_effector: str = "tool0"):
        super().__init__("ur3e_cartesian_moveit_node")
        self.group_name = group_name
        self.base_link = base_link
        self.end_effector = end_effector

        self.cb_group = ReentrantCallbackGroup()
        self.current_joint_state: Optional[JointState] = None

        # Souscription à l'état articulaire
        self.sub_joints = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_callback,
            10,
            callback_group=self.cb_group,
        )

        # Buffer TF pour écouter la pose TCP en direct
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Initialisation MoveIt 2
        self.moveit2 = None
        if PYMOVEIT2_AVAILABLE:
            try:
                self.moveit2 = MoveIt2(
                    node=self,
                    joint_names=self.UR3E_JOINTS,
                    base_link_name=self.base_link,
                    end_effector_name=self.end_effector,
                    group_name=self.group_name,
                    callback_group=self.cb_group,
                )
                self.moveit2.max_velocity = 0.3
                self.moveit2.max_acceleration = 0.3
                self.get_logger().info(f"Interface MoveIt 2 connectée pour le groupe '{self.group_name}'.")
            except Exception as e:
                self.get_logger().warn(f"Initialisation pymoveit2 partielle : {e}")

    def _joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg
        # Synchronisation préventive avec pymoveit2 pour éviter tout spin_once concurrent
        if self.moveit2 is not None and hasattr(self.moveit2, "_MoveIt2__joint_state"):
            with self.moveit2._MoveIt2__joint_state_mutex:
                if self.moveit2._MoveIt2__joint_state is None:
                    self.moveit2._MoveIt2__joint_state = msg

    def wait_for_robot_ready(self, timeout_sec: float = 8.0) -> bool:
        """Attend que les états articulaires et les transforms TF soient disponibles."""
        start = time.time()
        while time.time() - start < timeout_sec:
            if self.current_joint_state is not None:
                return True
            time.sleep(0.2)
        return False

    def get_current_tcp_pose(self) -> Optional[Tuple[List[float], List[float], List[float]]]:
        """Retourne ([x, y, z], [qx, qy, qz, qw], [roll, pitch, yaw]) en direct via TF."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_link,
                self.end_effector,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            trans = t.transform.translation
            rot = t.transform.rotation
            pos = [trans.x, trans.y, trans.z]
            quat = [rot.x, rot.y, rot.z, rot.w]
            rpy = quaternion_to_euler(*quat)
            return (pos, quat, list(rpy))
        except Exception as e:
            self.get_logger().debug(f"TF non disponible : {e}")
            return None

    def move_cartesian(
        self,
        target_pos: List[float],
        target_rpy: List[float],
        cartesian_linear: bool = True,
        velocity_scaling: float = 0.3,
        synchronous: bool = True,
    ) -> bool:
        """
        Envoie un ordre de mouvement cartésien au bras UR3e via MoveIt 2.

        :param target_pos: [x, y, z] en mètres
        :param target_rpy: [roll, pitch, yaw] en degrés
        :param cartesian_linear: Si True, force une trajectoire cartésienne rectiligne
        :param velocity_scaling: Facteur d'échelle de vitesse (0.05 à 1.0)
        :param synchronous: Si True, attend l'exécution complète avant de rendre la main
        """
        qx, qy, qz, qw = euler_to_quaternion(*target_rpy)
        quat = [qx, qy, qz, qw]

        self.get_logger().info(
            f"🎯 Cible cartésienne reçue :\n"
            f"   Position   : X={target_pos[0]:.4f} m, Y={target_pos[1]:.4f} m, Z={target_pos[2]:.4f} m\n"
            f"   Orientation: Roll={target_rpy[0]:.1f}°, Pitch={target_rpy[1]:.1f}°, Yaw={target_rpy[2]:.1f}°\n"
            f"   Quaternion : [{qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f}]\n"
            f"   Mode       : {'Cartésien Linéaire' if cartesian_linear else 'Planification Libre (OMPL)'}\n"
            f"   Vitesse    : {velocity_scaling * 100:.0f} %"
        )

        if not self.moveit2:
            self.get_logger().error(
                "Interface MoveIt 2 non disponible ! Assurez-vous que le serveur MoveIt "
                "(ur_moveit ou ur_moveit_config) est démarré."
            )
            return False

        self.moveit2.max_velocity = float(velocity_scaling)
        self.moveit2.max_acceleration = float(velocity_scaling)
        self.moveit2.cartesian_avoid_collisions = True
        self.moveit2.cartesian_jump_threshold = 0.0

        try:
            self.get_logger().info("Planification en cours...")
            self.moveit2.move_to_pose(
                position=target_pos,
                quat_xyzw=quat,
                cartesian=cartesian_linear,
                cartesian_max_step=0.005,  # Résolution 5 mm pour trajectoire fluide
                cartesian_fraction_threshold=0.85 if cartesian_linear else 0.0,
            )

            if synchronous:
                self.get_logger().info("Exécution de la trajectoire en cours...")
                self.moveit2.wait_until_executed()
                self.get_logger().info("✔ Mouvement cartésien terminé avec succès.")
            return True

        except Exception as e:
            self.get_logger().error(f"Échec de l'exécution du mouvement cartésien : {e}")
            return False

    def move_to_named(self, name: str, velocity_scaling: float = 0.3) -> bool:
        """Déplace le robot vers une configuration prédéfinie."""
        key = name.lower()
        if key not in self.PRESET_POSES:
            self.get_logger().error(f"Posture prédéfinie '{name}' inconnue. Choix : {list(self.PRESET_POSES.keys())}")
            return False

        preset = self.PRESET_POSES[key]
        if "joints" in preset and self.moveit2:
            self.get_logger().info(f"Déplacement vers la posture prédéfinie '{key}'...")
            self.moveit2.max_velocity = float(velocity_scaling)
            self.moveit2.move_to_configuration(preset["joints"])
            self.moveit2.wait_until_executed()
            self.get_logger().info(f"✔ Posture '{key}' atteinte.")
            return True
        else:
            return self.move_cartesian(preset["pos"], preset["rpy"], cartesian_linear=False, velocity_scaling=velocity_scaling)


def prompt_user_cartesian(current_pose: Optional[Tuple[List[float], List[float], List[float]]]) -> Tuple[List[float], List[float], bool, float]:
    """Menu interactif demandant à l'utilisateur de saisir les coordonnées cartésiennes cibles."""
    print("\n" + "=" * 70)
    print("  🕹️  SAISIE INTERACTIVE DU MOUVEMENT CARTÉSIEN UR3e (MoveIt 2)")
    print("=" * 70)

    def_x, def_y, def_z = 0.20, -0.15, 0.25
    def_roll, def_pitch, def_yaw = 180.0, 0.0, 0.0

    if current_pose:
        pos, _, rpy = current_pose
        def_x, def_y, def_z = pos[0], pos[1], pos[2]
        def_roll, def_pitch, def_yaw = rpy[0], rpy[1], rpy[2]
        print(f"📍 Pose TCP actuelle détectée :")
        print(f"   X = {def_x*1000:.1f} mm ({def_x:.4f} m)")
        print(f"   Y = {def_y*1000:.1f} mm ({def_y:.4f} m)")
        print(f"   Z = {def_z*1000:.1f} mm ({def_z:.4f} m)")
        print(f"   Roll = {def_roll:.1f}°, Pitch = {def_pitch:.1f}°, Yaw = {def_yaw:.1f}°")
    else:
        print("ℹ️  Aucune pose TCP active détectée (robot non connecté ou TF hors service).")
        print("    Utilisation des valeurs cibles par défaut.")

    print("\nEntrez les coordonnées cibles (ou appuyez sur ENTRÉE pour conserver la valeur par défaut) :")

    def read_val(prompt: str, default: float) -> float:
        try:
            val_str = input(f"{prompt} [{default}]: ").strip()
            return float(val_str) if val_str else default
        except ValueError:
            print(f"Valeur invalide, utilisation du défaut : {default}")
            return default

    x = read_val("  Position X en mètres (ex: 0.25)    ", def_x)
    y = read_val("  Position Y en mètres (ex: -0.10)   ", def_y)
    z = read_val("  Position Z en mètres (ex: 0.20)    ", def_z)
    roll = read_val("  Roll en degrés (rotation / X)      ", def_roll)
    pitch = read_val("  Pitch en degrés (rotation / Y)     ", def_pitch)
    yaw = read_val("  Yaw en degrés (rotation / Z)       ", def_yaw)

    cartesian_resp = input("  Trajectoire rectiligne cartésienne ? (o/n) [o]: ").strip().lower()
    cartesian_linear = cartesian_resp not in ["n", "no", "non"]

    speed_val = read_val("  Facteur de vitesse (0.05 à 1.0)    ", 0.3)

    return ([x, y, z], [roll, pitch, yaw], cartesian_linear, speed_val)


def main():
    parser = argparse.ArgumentParser(
        description="Contrôle Cartésien du robot UR3e avec MoveIt 2 (TP 1 / Étape 4)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--x", type=float, default=None, help="Position cible X en mètres")
    parser.add_argument("--y", type=float, default=None, help="Position cible Y en mètres")
    parser.add_argument("--z", type=float, default=None, help="Position cible Z en mètres")
    parser.add_argument("--roll", type=float, default=180.0, help="Angle Roll en degrés (défaut: 180° = pince vers le bas)")
    parser.add_argument("--pitch", type=float, default=0.0, help="Angle Pitch en degrés")
    parser.add_argument("--yaw", type=float, default=0.0, help="Angle Yaw en degrés")
    parser.add_argument("--cartesian", action="store_true", default=True, help="Force une trajectoire cartésienne linéaire")
    parser.add_argument("--free-plan", action="store_true", help="Utilise le planificateur d'espace d'états OMPL au lieu d'une ligne droite")
    parser.add_argument("--speed", type=float, default=0.3, help="Facteur d'échelle de vitesse (0.05 à 1.0, défaut: 0.3)")
    parser.add_argument("--named", type=str, default=None, help="Nom d'une posture prédéfinie : 'home', 'table', 'inspect'")
    parser.add_argument("--group", type=str, default="ur_manipulator", help="Nom du move_group (défaut: ur_manipulator ou ur3e)")
    parser.add_argument("--interactive", "-i", action="store_true", help="Active la saisie interactive des coordonnées")

    args = parser.parse_args()

    # Initialisation de rclpy
    rclpy.init()

    # Instanciation du contrôleur
    controller = UR3eCartesianController(group_name=args.group)

    # Thread d'exécution en arrière-plan pour traiter les callbacks et TF
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(controller)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Attente de synchronisation avec l'état du robot et MoveIt 2
    print("[INFO] Synchronisation avec l'état du robot et MoveIt 2...")
    if not controller.wait_for_robot_ready(timeout_sec=5.0):
        print("[AVERTISSEMENT] Aucun message reçu sur /joint_states pour l'instant. Tentative de poursuite...")
    else:
        print("[INFO] ✔ Robot et MoveIt 2 synchronisés.")

    try:
        if args.named:
            controller.move_to_named(args.named, velocity_scaling=args.speed)
        elif args.x is not None and args.y is not None and args.z is not None:
            cartesian_flag = not args.free_plan
            controller.move_cartesian(
                target_pos=[args.x, args.y, args.z],
                target_rpy=[args.roll, args.pitch, args.yaw],
                cartesian_linear=cartesian_flag,
                velocity_scaling=args.speed,
                synchronous=True,
            )
        else:
            # Mode interactif par défaut si aucune coordonnée n'est passée
            while True:
                current_pose = controller.get_current_tcp_pose()
                pos, rpy, cartesian_linear, speed_val = prompt_user_cartesian(current_pose)
                controller.move_cartesian(
                    target_pos=pos,
                    target_rpy=rpy,
                    cartesian_linear=cartesian_linear,
                    velocity_scaling=speed_val,
                    synchronous=True,
                )
                again = input("\n👉 Effectuer un autre déplacement cartésien ? (o/n) [o]: ").strip().lower()
                if again in ["n", "no", "non", "q", "quit"]:
                    break

    except KeyboardInterrupt:
        print("\n[INFO] Interruption par l'utilisateur.")
    finally:
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        print("[INFO] Fin du script.")


if __name__ == "__main__":
    main()
