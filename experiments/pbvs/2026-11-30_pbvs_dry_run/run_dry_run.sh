#!/bin/bash
# PBVS DRY RUN on the real D435: camera + ArUco pose + pbvs_dry_run (publishes only /pbvs/dry_run/*).
# NO ROBOT COMMAND. Does not start the UR driver (joint states optional).
#   bash run_dry_run.sh [run_name] [extra launch args, e.g. pbvs_coupling:=true show_window:=false]
# Window: q closes. Writes run_<name>/{pbvs.csv, poses.csv, launch.log}.
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$HERE/run_${1:-1}"; shift
REPO="$HERE/../../.."
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }   # real processes only (not shell command lines)
if running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator|lib/ur3e_pbvs/pbvs_dry_run" > /dev/null; then
  echo "A camera / pose / PBVS node is already running; stop it first:"
  running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator|lib/ur3e_pbvs/pbvs_dry_run" | cut -c1-100; exit 1
fi
rm -rf "$OUT"; mkdir -p "$OUT"
SID=""
stop_all() {
  trap - EXIT INT TERM
  [ -z "$SID" ] && return
  for sig in INT TERM KILL; do
    pkill -"$sig" -s "$SID" 2>/dev/null
    for i in $(seq 1 16); do pgrep -s "$SID" > /dev/null || break; sleep 0.5; done
    pgrep -s "$SID" > /dev/null || break; echo "still running after SIG$sig, escalating"
  done
  echo "camera, pose and PBVS dry-run nodes stopped"
}
trap stop_all EXIT INT TERM
setsid ros2 launch ur3e_bringup pbvs_dry_run.launch.py log_path:="$OUT/pbvs.csv" pose_log_path:="$OUT/poses.csv" "$@" > "$OUT/launch.log" 2>&1 &
sleep 1
SID=$(ps -o sid= -p "$(running "ros2 launch ur3e_bringup pbvs_dry_run.launch.py log_path:=$OUT" | tail -1 | cut -d" " -f1)" | tr -d ' ')
echo "dry run started (no robot command); close the window with q, or Ctrl+C"
while running "lib/ur3e_pbvs/pbvs_dry_run" > /dev/null || [ $SECONDS -lt 15 ]; do sleep 1; [ -n "$DURATION" ] && [ $SECONDS -ge "$DURATION" ] && break; done
stop_all
echo "recorded: $OUT"
