"""PBVS DRY RUN: camera + ArUco pose (desired pose 200 mm) + pbvs_dry_run. NO ROBOT COMMAND.

  ros2 launch ur3e_bringup pbvs_dry_run.launch.py [pbvs_coupling:=false] [log_path:=<csv>]

Does NOT start the UR driver. Joint states (/joint_states) are optional: without them the node uses a nominal
q for the Jacobian and shows the camera twist only. pbvs_dry_run publishes only on /pbvs/dry_run/*.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pbvs = FindPackageShare('ur3e_pbvs')
    desired = PathJoinSubstitution([pbvs, 'config', 'desired_pose_200mm.yaml'])
    pose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ur3e_bringup'), 'launch', 'aruco_pose.launch.py'])),
        launch_arguments={'color_profile': '640,480,60', 'desired_pose_file': desired,
                          'log_path': LaunchConfiguration('pose_log_path')}.items(),
    )
    node = Node(package='ur3e_pbvs', executable='pbvs_dry_run', name='pbvs_dry_run', output='screen', emulate_tty=True,
                parameters=[PathJoinSubstitution([pbvs, 'config', 'pbvs.yaml']),
                            {'desired_pose_file': desired,
                             'pbvs_coupling': ParameterValue(LaunchConfiguration('pbvs_coupling'), value_type=bool),
                             'show_window': ParameterValue(LaunchConfiguration('show_window'), value_type=bool),
                             'log_path': LaunchConfiguration('log_path')}])
    return LaunchDescription([
        DeclareLaunchArgument('pbvs_coupling', default_value='false'),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('log_path', default_value=''),
        DeclareLaunchArgument('pose_log_path', default_value=''),
        GroupAction([pose], scoped=True),   # scoped: the include's own 'log_path' etc. must not leak into ours
        node,
    ])
