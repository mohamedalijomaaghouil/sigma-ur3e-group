#!/bin/bash
# Robot body model for self-collision checks (move_group + tool on tool0). Needs run_ur_driver.sh. Never moves the robot.
#   bash run_collision_model.sh [launch_rviz:=true]        (Ctrl+C stops it)
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
LOG="$HERE/collision_model_$(date +%H%M%S).log"
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }
running "moveit_ros_move_group/move_group|lib/moveit_ros_move_group" > /dev/null && { echo "move_group already running"; exit 1; }
SID=""
stop_all() { trap - EXIT INT TERM; [ -z "$SID" ] && return
  for sig in INT TERM KILL; do pkill -"$sig" -s "$SID" 2>/dev/null; for i in $(seq 1 16); do pgrep -s "$SID" >/dev/null || break; sleep 0.5; done
    pgrep -s "$SID" >/dev/null || break; done; echo "collision model stopped"; }
trap stop_all EXIT INT TERM
setsid ros2 launch ur3e_bringup collision_model.launch.py "$@" > "$LOG" 2>&1 &
sleep 1; SID=$(ps -o sid= -p "$(running "collision_model.launch.py" | tail -1 | cut -d' ' -f1)" | tr -d ' ')
for i in $(seq 1 120); do grep -q -e "current state:" -e "tool_collision_model.*ERROR\|process has died" "$LOG" && break; sleep 0.5; done
if grep -q "current state:" "$LOG"; then echo "collision model up: $(grep -o 'current state: .*' "$LOG" | sed 's/\x1b\[[0-9;]*m//g')  (log $LOG)"
else echo "!! collision model did not come up. See $LOG"; exit 1; fi
while pgrep -s "$SID" > /dev/null; do sleep 1; done
