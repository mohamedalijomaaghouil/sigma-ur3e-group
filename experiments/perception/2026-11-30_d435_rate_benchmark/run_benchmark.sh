#!/bin/bash
# Benchmark camera profiles with the shared ArUco pipeline (camera + detector only, no robot).
# Usage (repository root): bash experiments/perception/2026-11-30_d435_rate_benchmark/run_benchmark.sh [DURATION_S] [PROFILE ...]
# Keep the cube and the table still during the whole run.
HERE=$(cd "$(dirname "$0")" && pwd)
DURATION=${1:-60}; shift || true
PROFILES=${*:-"640,480,30 640,480,60 960,540,60"}
source /opt/ros/humble/setup.bash
source "$HERE/../../../ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
set -u   # after sourcing ROS (its setup scripts use unset variables)
for P in $PROFILES; do
  TAG=$(echo "$P" | awk -F, '{print $1"x"$2"_"$3"hz"}')
  OUT="$HERE/runs/$TAG"; mkdir -p "$OUT"
  echo "=== $P -> $OUT"
  setsid ros2 launch ur3e_bringup perception.launch.py color_profile:=$P publish_debug_image:=false \
      timing_log_path:="$OUT/timing.csv" > "$OUT/launch.log" 2>&1 &
  LPID=$!
  for i in $(seq 1 40); do grep -q "RealSense Node Is Up" "$OUT/launch.log" && break; sleep 0.5; done
  sleep 5   # warm-up (auto exposure settles)
  CAM=$(pgrep -f "realsense2_camera_node" | head -1)
  DET=$(pgrep -f "lib/ur3e_perception/aruco_detector" | head -1)
  python3 "$HERE/monitor.py" "$OUT" "$DURATION" "$CAM" "$DET"
  kill -INT -- -$LPID; sleep 4; kill -TERM -- -$LPID 2>/dev/null; wait $LPID 2>/dev/null
  sleep 2
done
echo "benchmark done"
