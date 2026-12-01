#!/bin/bash
# UR driver for PBVS motion: scaled_joint_trajectory_controller (activated when the External Control program
# PLAYS on the pendant; the driver's controller_stopper keeps it inactive otherwise). INSTALLED kinematics.
#   bash run_ur_driver.sh [robot_ip]          (Ctrl+C stops it)
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
IP=${1:-192.168.1.102}
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
KIN="$REPO/ros2_ws/src/ur3e_bringup/config/calibration/ur3e_kinematics.yaml"
LOG="$HERE/ur_driver_$(date +%H%M%S).log"
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }
running "ur_ros2_control_node" > /dev/null && { echo "a UR driver is already running"; exit 1; }
SID=""
stop_all() { trap - EXIT INT TERM; [ -z "$SID" ] && return
  for sig in INT TERM KILL; do pkill -"$sig" -s "$SID" 2>/dev/null; for i in $(seq 1 16); do pgrep -s "$SID" >/dev/null || break; sleep 0.5; done
    pgrep -s "$SID" >/dev/null || break; done; echo "UR driver stopped"; }
trap stop_all EXIT INT TERM
setsid ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:="$IP" kinematics_params_file:="$KIN" \
  initial_joint_controller:=scaled_joint_trajectory_controller activate_joint_controller:=true \
  launch_rviz:=false launch_dashboard_client:=false > "$LOG" 2>&1 &
sleep 1; SID=$(ps -o sid= -p "$(running "ur_control.launch.py ur_type:=ur3e robot_ip:=$IP" | tail -1 | cut -d' ' -f1)" | tr -d ' ')
echo "UR driver started (log $LOG)"; while pgrep -s "$SID" > /dev/null; do sleep 1; done
