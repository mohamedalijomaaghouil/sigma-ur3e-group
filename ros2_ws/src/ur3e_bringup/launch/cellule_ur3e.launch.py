"""
ROS 2 Jazzy Python bringup for the UR3e + RealSense D435 Eye-in-Hand workcell.

Environment: Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco.
Publishes the calibrated static Hand-Eye transform from config/ur3e_d435.calib
while disabling duplicate camera-side TF broadcasting (publish_tf:=false).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _load_handeye_args(calib_path: str):
    tx, ty, tz = "0.07035859", "-0.03786071", "0.03091576"
    qx, qy, qz, qw = "-0.00623795", "-0.00064726", "0.69414682", "0.71980612"
    if os.path.isfile(calib_path):
        try:
            with open(calib_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            tr = data.get("transform", {})
            t = tr.get("translation", {})
            r = tr.get("rotation", {})
            if all(k in t for k in ("x", "y", "z")) and all(k in r for k in ("x", "y", "z", "w")):
                tx, ty, tz = str(t["x"]), str(t["y"]), str(t["z"])
                qx, qy, qz, qw = str(r["x"]), str(r["y"]), str(r["z"]), str(r["w"])
        except Exception:
            pass
    return ["--x", tx, "--y", ty, "--z", tz, "--qx", qx, "--qy", qy, "--qz", qz, "--qw", qw]


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("ur3e_bringup")
    calib_file = os.path.join(bringup_share, "config", "ur3e_d435.calib")
    kinematics_file = os.path.join(bringup_share, "config", "my_ur3e_calibration.yaml")
    rviz_cfg = os.path.join(bringup_share, "rviz", "ur3e_realsense_view.rviz")

    sim = LaunchConfiguration("sim")
    robot_ip = LaunchConfiguration("robot_ip")
    reverse_ip = LaunchConfiguration("reverse_ip")
    launch_camera = LaunchConfiguration("launch_camera")
    launch_rviz = LaunchConfiguration("launch_rviz")

    ur_driver_pkg = get_package_share_directory("ur_robot_driver")
    ur_moveit_pkg = get_package_share_directory("ur_moveit_config")
    realsense_pkg = get_package_share_directory("realsense2_camera")

    ur_real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur_driver_pkg, "launch", "ur_control.launch.py")),
        condition=UnlessCondition(sim),
        launch_arguments={
            "ur_type": "ur3e",
            "robot_ip": robot_ip,
            "reverse_ip": reverse_ip,
            "kinematics_params_file": kinematics_file,
            "launch_rviz": "false",
        }.items(),
    )

    ur_mock = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur_driver_pkg, "launch", "ur_control.launch.py")),
        condition=IfCondition(sim),
        launch_arguments={
            "ur_type": "ur3e",
            "robot_ip": "127.0.0.1",
            "use_mock_hardware": "true",
            "launch_rviz": "false",
        }.items(),
    )

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur_moveit_pkg, "launch", "ur_moveit.launch.py")),
        launch_arguments={"ur_type": "ur3e", "launch_rviz": "false"}.items(),
    )

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(realsense_pkg, "launch", "rs_launch.py")),
        condition=IfCondition(launch_camera),
        launch_arguments={
            "initial_reset": "false",
            "enable_color": "true",
            "enable_depth": "false",
            "publish_tf": "false",
            "rgb_camera.color_profile": "640x480x30",
        }.items(),
    )

    handeye_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tool0_to_camera_optical_tf",
        arguments=_load_handeye_args(calib_file)
        + ["--frame-id", "tool0", "--child-frame-id", "camera_color_optical_frame"],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(launch_rviz),
        arguments=["-d", rviz_cfg],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="Use ROS 2 Jazzy mock hardware"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.1.102"),
        DeclareLaunchArgument("reverse_ip", default_value="192.168.1.101"),
        DeclareLaunchArgument("launch_camera", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="false"),
        ur_real,
        ur_mock,
        moveit,
        realsense,
        handeye_tf,
        rviz,
    ])
