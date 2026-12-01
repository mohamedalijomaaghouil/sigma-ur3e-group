"""Robot body model for self-collision checks: move_group (ur_moveit_config: UR3e URDF + SRDF, no RViz, no Servo)
+ tool_collision_model (attaches the 2FG7 meshes and the D435 box at our hand-eye pose to tool0)
+ cube_twin (cube placed in the scene from the ArUco pose; needs the camera + pose nodes, e.g. run_servo.sh).

  ros2 launch ur3e_bringup collision_model.launch.py [launch_rviz:=true] [cube_twin:=false] [cube_edge_m:=0.045]

Needs the UR driver running (/joint_states). Provides /check_state_validity. Never moves the robot by itself.
Note: ur_moveit_config builds the URDF with the NOMINAL UR3e kinematics (~1 mm from our calibration; irrelevant
for collision checking).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={'ur_type': 'ur3e', 'launch_rviz': LaunchConfiguration('launch_rviz'),
                          'launch_servo': 'false'}.items())
    tool = Node(package='ur3e_control', executable='tool_collision_model', name='tool_collision_model', output='screen')
    cube = Node(package='ur3e_control', executable='cube_twin', name='cube_twin', output='screen',
                parameters=[{'cube_edge_m': LaunchConfiguration('cube_edge_m')}], condition=IfCondition(LaunchConfiguration('cube_twin')))
    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('cube_twin', default_value='true'),
        DeclareLaunchArgument('cube_edge_m', default_value='0.045', description='cube edge [m] (measured 01/12/2026)'),
        moveit,
        TimerAction(period=3.0, actions=[tool, cube]),          # the node also waits for move_group's services
    ])
