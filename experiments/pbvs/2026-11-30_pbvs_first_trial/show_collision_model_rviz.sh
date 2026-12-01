#!/bin/bash
# VIEW-ONLY RViz of the body model (robot collision geometry + attached tool) from the running move_group.
# No MotionPlanning panel: nothing here can plan or execute. Needs run_collision_model.sh. Close the window to stop.
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
# shells started from the VS Code snap leak its GTK/locale paths, which break rviz2 (libpthread symbol error)
unset GTK_PATH GTK_EXE_PREFIX LOCPATH GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR GTK_IM_MODULE_FILE
[ -n "${XDG_DATA_DIRS_VSCODE_SNAP_ORIG+x}" ] && export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
[ -n "${XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG+x}" ] && export XDG_CONFIG_DIRS="$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG"
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
PARAMS=$(mktemp --suffix=.yaml)
python3 - "$PARAMS" <<'PY'
import sys, rclpy, yaml
from rcl_interfaces.srv import GetParameters
rclpy.init(); n = rclpy.create_node('rviz_param_fetch')
cli = n.create_client(GetParameters, '/move_group/get_parameters')
if not cli.wait_for_service(timeout_sec=10): sys.exit('move_group not running (start run_collision_model.sh)')
names = ['robot_description', 'robot_description_semantic']
f = cli.call_async(GetParameters.Request(names=names)); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
vals = {k: v.string_value for k, v in zip(names, f.result().values)}
yaml.safe_dump({'rviz_collision_model': {'ros__parameters': vals}}, open(sys.argv[1], 'w'))
PY
[ $? -eq 0 ] || exit 1
rviz2 -d "$REPO/ros2_ws/src/ur3e_bringup/rviz/collision_model.rviz" --ros-args -r __node:=rviz_collision_model --params-file "$PARAMS"
rm -f "$PARAMS"
