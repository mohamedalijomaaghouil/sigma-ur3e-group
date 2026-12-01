#!/bin/bash
# Quick FUNCTIONAL live check (not a quantitative experiment): metric pose (35 mm marker, factory intrinsics),
# teach mode, response to motion, target loss and recovery. Camera + pose node only.
# The camera is on the robot flange: the ROBOT IS NOT MOVED OR COMMANDED; the operator moves the cube.
#   bash quick_check.sh [run_name]        # operator window, step by step: SPACE records each step, q closes
# Writes run_<name>/{poses.csv, phases.csv, bag/, launch.log, desired.yaml}; then: python3 analyse.py run_<name>
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$HERE/run_${1:-1}"
REPO="$HERE/../../.."
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1

running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }   # real processes only (not shell command lines)
if running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator" > /dev/null; then
  echo "A camera or pose node is already running (it would fight for the D435):"
  running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator" | cut -c1-100
  echo "Stop it first (Ctrl+C in its terminal, or: pkill -f realsense2_camera_node)."; exit 1
fi
rm -rf "$OUT"; mkdir -p "$OUT"

SIDS=()
stop_all() {   # INT, then TERM, then KILL every process of our sessions, until none is left
  trap - EXIT INT TERM
  local alive=0
  for sig in INT TERM KILL; do
    for s in "${SIDS[@]}"; do pkill -"$sig" -s "$s" 2>/dev/null; done
    for i in $(seq 1 16); do
      alive=0; for s in "${SIDS[@]}"; do pgrep -s "$s" > /dev/null && alive=1; done
      [ $alive = 0 ] && break; sleep 0.5
    done
    [ $alive = 0 ] && break
    echo "still running after SIG$sig, escalating"
  done
  echo "camera and pose node stopped"
}
trap stop_all EXIT INT TERM

setsid ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60 log_path:="$OUT/poses.csv" > "$OUT/launch.log" 2>&1 &
echo "starting camera + pose node..."
sleep 1
SIDS+=("$(ps -o sid= -p "$(pgrep -nf "log_path:=$OUT/poses.csv")" | tr -d ' ')")
for i in $(seq 1 40); do grep -q "RealSense Node Is Up" "$OUT/launch.log" && break; sleep 0.5; done
setsid ros2 bag record -o "$OUT/bag" /perception/aruco/marker_pose /perception/aruco/pose_status \
     /perception/aruco/marker_pose_desired > "$OUT/bag.log" 2>&1 &
sleep 1
SIDS+=("$(ps -o sid= -p "$(pgrep -nf "ros2 bag record -o $OUT/bag")" | tr -d ' ')")
sleep 2
DES_DIR="$HOME/.ros/ur3e_desired_poses"; BEFORE=$(ls -t "$DES_DIR" 2>/dev/null | head -1)
python3 "$HERE/guide.py" "$OUT"
stop_all
NEW=$(ls -t "$DES_DIR" 2>/dev/null | head -1)
[ -n "$NEW" ] && [ "$NEW" != "$BEFORE" ] && cp "$DES_DIR/$NEW" "$OUT/desired.yaml"
echo "recorded: $OUT"
