#!/bin/bash
# Hand-eye capture session. NO ROBOT COMMAND: UR driver read-only (activate_joint_controller:=false, no External
# Control program, no controller switch), camera + ArUco pose node, capture window (freedrive by the operator).
#   bash run_capture.sh [robot_ip]
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
IP=${1:-192.168.1.102}
KIN="$REPO/experiments/calibration/2026-11-30_ur_kinematics/ur3e_192.168.1.102_calibration.yaml"   # our robot (ur_calibration)
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }
if running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator|ur_ros2_control_node" > /dev/null; then
  echo "camera / pose / UR driver already running; stop it first"; running "realsense2_camera_node|aruco_pose_estimator|ur_ros2_control_node" | cut -c1-90; exit 1
fi
SIDS=()
stop_all() {
  trap - EXIT INT TERM
  for sig in INT TERM KILL; do
    for s in "${SIDS[@]}"; do pkill -"$sig" -s "$s" 2>/dev/null; done
    alive=0; for i in $(seq 1 16); do alive=0; for s in "${SIDS[@]}"; do pgrep -s "$s" > /dev/null && alive=1; done; [ $alive = 0 ] && break; sleep 0.5; done
    [ $alive = 0 ] && break; echo "still running after SIG$sig, escalating"
  done
  echo "UR driver, camera and pose node stopped"
}
trap stop_all EXIT INT TERM
setsid ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:="$IP" kinematics_params_file:="$KIN" \
   activate_joint_controller:=false launch_rviz:=false launch_dashboard_client:=false > "$HERE/ur_driver.log" 2>&1 &
sleep 1; SIDS+=("$(ps -o sid= -p "$(running "ur_control.launch.py ur_type:=ur3e robot_ip:=$IP" | tail -1 | cut -d' ' -f1)" | tr -d ' ')")
setsid ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60 > "$HERE/pose.log" 2>&1 &
sleep 1; SIDS+=("$(ps -o sid= -p "$(running "ros2 launch ur3e_bringup aruco_pose.launch.py" | tail -1 | cut -d' ' -f1)" | tr -d ' ')")
for i in $(seq 1 40); do grep -q "RealSense Node Is Up" "$HERE/pose.log" && break; sleep 0.5; done
sleep 3
python3 "$HERE/capture_handeye.py" "$HERE" "$KIN"
stop_all
