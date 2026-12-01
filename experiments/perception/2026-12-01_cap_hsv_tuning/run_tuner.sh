#!/bin/bash
# Cap HSV tuning (method A): D435 640x480@60 + hsv_tuner. The robot is NOT commanded (stays where it is).
#   bash run_tuner.sh [params_file:=<yaml>] [session_file:=<yaml>]   q in the tuner window closes everything
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }
running "realsense2_camera_node" > /dev/null && { echo "a camera node is already running: refusing"; exit 1; }
PF=""; SF=""; for a in "$@"; do case "$a" in params_file:=*) PF="${a#params_file:=}";; session_file:=*) SF="${a#session_file:=}";; esac; done
SID=""
stop_all() { trap - EXIT INT TERM; [ -z "$SID" ] && return
  for sig in INT TERM KILL; do pkill -"$sig" -s "$SID" 2>/dev/null; for i in $(seq 1 16); do pgrep -s "$SID" >/dev/null || break; sleep 0.5; done
    pgrep -s "$SID" >/dev/null || break; done; echo "camera stopped"; }
trap stop_all EXIT INT TERM
setsid ros2 launch ur3e_bringup camera.launch.py color_profile:=640,480,60 > "$HERE/camera_$(date +%H%M%S).log" 2>&1 &
sleep 1; SID=$(ps -o sid= -p "$(running "camera.launch.py color_profile:=640,480,60" | tail -1 | cut -d' ' -f1)" | tr -d ' ')
ARGS=(-p out_dir:="$HERE"); [ -n "$PF" ] && ARGS+=(-p params_file:="$PF"); [ -n "$SF" ] && ARGS+=(-p session_file:="$SF")
ros2 run ur3e_perception hsv_tuner --ros-args "${ARGS[@]}"
