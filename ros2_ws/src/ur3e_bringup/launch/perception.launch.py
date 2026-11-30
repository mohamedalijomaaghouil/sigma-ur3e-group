"""Camera + shared ArUco detector in one launch, with the camera profile as an argument.

  ros2 launch ur3e_bringup perception.launch.py color_profile:=640,480,30
  ros2 launch ur3e_bringup perception.launch.py color_profile:=960,540,60 publish_debug_image:=false

Arguments passed to camera.launch.py: color_profile (required), serial_no, auto_exposure, exposure.
Detector: aruco_params (YAML, default: ur3e_perception/config/aruco.yaml), publish_debug_image,
timing_log_path (CSV of per-frame timing, benchmarks only; '' = off).
The detector itself has no resolution or rate setting: it processes whatever the camera publishes.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_launch = PathJoinSubstitution([FindPackageShare('ur3e_bringup'), 'launch', 'camera.launch.py'])
    passed = ('color_profile', 'serial_no', 'auto_exposure', 'exposure')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={k: LaunchConfiguration(k) for k in passed}.items(),
    )
    detector = Node(
        package='ur3e_perception',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        emulate_tty=True,
        parameters=[LaunchConfiguration('aruco_params'),
                    {'publish_debug_image': ParameterValue(LaunchConfiguration('publish_debug_image'), value_type=bool),
                     'timing_log_path': LaunchConfiguration('timing_log_path')}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('color_profile',
                              description="Required. '<width>,<height>,<fps>', e.g. 640,480,30 or 960,540,60."),
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('auto_exposure', default_value='true'),
        DeclareLaunchArgument('exposure', default_value=''),
        DeclareLaunchArgument('aruco_params', default_value=PathJoinSubstitution(
            [FindPackageShare('ur3e_perception'), 'config', 'aruco.yaml'])),
        DeclareLaunchArgument('publish_debug_image', default_value='true'),
        DeclareLaunchArgument('timing_log_path', default_value=''),
        camera,
        detector,
    ])
