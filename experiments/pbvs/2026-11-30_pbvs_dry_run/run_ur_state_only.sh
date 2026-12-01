#!/bin/bash
# UR3e driver in READ-ONLY use for the PBVS dry run: /joint_states only.
# activate_joint_controller:=false (no motion controller active), no controller switch, External Control program
# NOT played on the pendant, no RViz, no dashboard client. Nothing here sends a command to the robot.
#   bash run_ur_state_only.sh [robot_ip]          # Ctrl+C / SIGINT stops it (INT -> TERM -> KILL of its session)
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
IP=${1:-192.168.1.102}
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
KIN="$REPO/ros2_ws/src/ur3e_bringup/config/calibration/preliminary/my_ur3e_calibration.yaml"
LOG="$HERE/ur_driver_$(date +%Y%m%d_%H%M%S).log"
SID=""
stop_all() {
  trap - EXIT INT TERM; [ -z "$SID" ] && return
  for sig in INT TERM KILL; do
    pkill -"$sig" -s "$SID" 2>/dev/null
    for i in $(seq 1 16); do pgrep -s "$SID" > /dev/null || break; sleep 0.5; done
    pgrep -s "$SID" > /dev/null || break; echo "still running after SIG$sig, escalating"
  done
  echo "UR driver stopped"
}
trap stop_all EXIT INT TERM
setsid ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:="$IP" \
   kinematics_params_file:="$KIN" activate_joint_controller:=false launch_rviz:=false launch_dashboard_client:=false \
   > "$LOG" 2>&1 &
sleep 1
SID=$(ps -o sid= -p "$(pgrep -af "ur_control.launch.py ur_type:=ur3e robot_ip:=$IP" | grep -v -e "bash -c" -e pgrep | tail -1 | cut -d' ' -f1)" | tr -d ' ')
echo "UR driver (state only) started, log: $LOG"
while pgrep -s "$SID" > /dev/null; do sleep 1; done
