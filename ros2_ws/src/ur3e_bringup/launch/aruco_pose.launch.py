"""Camera + ArUco pose estimator (+ optional RViz), the camera profile and the marker size as arguments.

  ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60
  ... desired_pose_file:=<yaml> rviz:=true log_path:=<csv> [marker_side_m:=<other marker, m>]

The pose node runs the shared detector (ur3e_perception.core) in-process; the separate aruco_detector
node is not needed for PBVS. The marker side comes from pose_params (aruco_pose.yaml: 0.035 m, measured
30/11/2026); marker_side_m overrides it only when given. Without a valid side every pose is invalid.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('ur3e_pose_estimation')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ur3e_bringup'), 'launch', 'camera.launch.py'])),
        launch_arguments={k: LaunchConfiguration(k) for k in ('color_profile', 'serial_no', 'auto_exposure',
                                                              'exposure')}.items(),
    )
    def pose_node(context):
        overrides = {'desired_pose_file': LaunchConfiguration('desired_pose_file'),
                     'log_path': LaunchConfiguration('log_path'),
                     'compare_method': LaunchConfiguration('compare_method')}
        side = LaunchConfiguration('marker_side_m').perform(context).strip()
        if side:                                  # override only when given; otherwise pose_params decides
            overrides['marker_side_m'] = float(side)
        return [Node(package='ur3e_pose_estimation', executable='aruco_pose_estimator', name='aruco_pose_estimator',
                     output='screen', emulate_tty=True,
                     parameters=[LaunchConfiguration('pose_params'), overrides])]

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'aruco_pose.rviz'])],
                condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([
        DeclareLaunchArgument('color_profile', default_value='640,480,60'),
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('auto_exposure', default_value='true'),
        DeclareLaunchArgument('exposure', default_value=''),
        DeclareLaunchArgument('marker_side_m', default_value='',
                              description='Optional override of the marker side [m]; default: pose_params value.'),
        DeclareLaunchArgument('pose_params', default_value=PathJoinSubstitution([pkg, 'config', 'aruco_pose.yaml'])),
        DeclareLaunchArgument('desired_pose_file', default_value=''),
        DeclareLaunchArgument('log_path', default_value=''),
        DeclareLaunchArgument('compare_method', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
        camera, OpaqueFunction(function=pose_node), rviz,
    ])
