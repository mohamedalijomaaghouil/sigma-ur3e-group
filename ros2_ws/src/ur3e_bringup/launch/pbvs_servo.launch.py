"""PBVS SERVO (robot motion when ARMED): camera + ArUco pose (desired 200 mm) + pbvs_servo + pbvs_monitor.

  ros2 launch ur3e_bringup pbvs_servo.launch.py [log_path:=<csv>] [pose_log_path:=<csv>] [servo_params:=<yaml>]
  servo_params: servo settings file (default: ur3e_pbvs/config/pbvs_servo.yaml), e.g. a run's pbvs_servo_used.yaml

Prerequisites (not started here): UR driver with scaled_joint_trajectory_controller ACTIVE and the External
Control program PLAYING on the pendant (operator). pbvs_servo starts DISARMED; arm from the monitor (SPACE).
The monitor holds the operator's disarm keys: if it exits for ANY reason (q, crash, window closed, killed), the
whole launch shuts down and pbvs_servo sends its final stop segment.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pbvs = FindPackageShare('ur3e_pbvs')
    desired = PathJoinSubstitution([pbvs, 'config', 'desired_pose_200mm.yaml'])
    pose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ur3e_bringup'), 'launch', 'aruco_pose.launch.py'])),
        launch_arguments={'color_profile': '640,480,60', 'desired_pose_file': desired,
                          'log_path': LaunchConfiguration('pose_log_path')}.items())
    servo = Node(package='ur3e_pbvs', executable='pbvs_servo', name='pbvs_servo', output='screen', emulate_tty=True,
                 parameters=[LaunchConfiguration('servo_params'),
                             {'desired_pose_file': desired, 'log_path': LaunchConfiguration('log_path')}])
    monitor = Node(package='ur3e_pbvs', executable='pbvs_monitor', name='pbvs_monitor', output='screen',
                   parameters=[{'window_geometry': LaunchConfiguration('monitor_geometry')}],
                   on_exit=[Shutdown(reason='pbvs_monitor exited: stopping the servo')])   # monitor = dead-man
    return LaunchDescription([
        DeclareLaunchArgument('log_path', default_value=''),
        DeclareLaunchArgument('monitor_geometry', default_value='', description="monitor window 'x,y,width' (empty: natural size)"),
        DeclareLaunchArgument('servo_params', default_value=PathJoinSubstitution([pbvs, 'config', 'pbvs_servo.yaml'])),
        DeclareLaunchArgument('pose_log_path', default_value=''),
        GroupAction([pose], scoped=True),
        servo, monitor,
    ])
