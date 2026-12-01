#!/bin/bash
# One static run of the full pipeline (D435 640x480@60 -> aruco_pose_estimator, ippe_square_lm, marker 35 mm,
# FACTORY intrinsics). Camera + pose node only; no robot, no controller.
#
#   bash run_position.sh <label> [duration_s]          # e.g. d20, d30, d40, d60 (20 s each)
#   TEACH_AT=8 bash run_position.sh t30 20             # teach the desired pose 8 s into the run
#   DESIRED=runs/t30/desired.yaml bash run_position.sh t30_back 20
#   VIDEO=1 bash run_position.sh demo 60               # also record raw + annotated video (data/, not in git)
#
# Writes runs/<label>/{poses.csv, monitor/, launch.log, [desired.yaml, teach_call.txt]}.
# VIDEO adds a subscriber that draws the overlay: do not use it for the rate measurement runs.
HERE=$(cd "$(dirname "$0")" && pwd)
LABEL=$1; DUR=${2:-20}
[ -z "$LABEL" ] && { echo "usage: $0 <label> [duration_s]"; exit 1; }
OUT="$HERE/runs/$LABEL"; mkdir -p "$OUT"
REPO="$HERE/../../.."
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
ARGS="color_profile:=640,480,60 log_path:=$OUT/poses.csv"
[ -n "$DESIRED" ] && ARGS="$ARGS desired_pose_file:=$(realpath "$DESIRED")"
setsid ros2 launch ur3e_bringup aruco_pose.launch.py $ARGS > "$OUT/launch.log" 2>&1 &
L=$!
for i in $(seq 1 40); do grep -q "RealSense Node Is Up" "$OUT/launch.log" && break; sleep 0.5; done
sleep 4   # auto exposure settles
CAM=$(pgrep -f realsense2_camera_node | head -1); POSE=$(pgrep -f "lib/ur3e_pose_estimation/aruco_pose_estimator" | head -1)
DES_DIR="$HOME/.ros/ur3e_desired_poses"; BEFORE=$(ls -t "$DES_DIR" 2>/dev/null | head -1)
if [ -n "$TEACH_AT" ]; then (sleep "$TEACH_AT"; ros2 service call /aruco_pose_estimator/teach_desired_pose std_srvs/srv/Trigger > "$OUT/teach_call.txt" 2>&1) & fi
if [ -n "$VIDEO" ]; then
  python3 "$REPO/experiments/perception/2026-11-30_aruco_d435/record_video.py" "$REPO/data/pose_estimation/2026-11-30_aruco_pose_metric_factory_video/$LABEL" \
     --fps 60 --annotated-topic /perception/aruco/pose_debug_image > "$OUT/video.log" 2>&1 &
  V=$!
fi
echo "recording $LABEL for $DUR s: keep the camera and the cube still"
python3 "$REPO/experiments/perception/2026-11-30_d435_rate_benchmark/monitor.py" "$OUT/monitor" "$DUR" "$CAM" "$POSE"
[ -n "$VIDEO" ] && { kill -INT $V; wait $V 2>/dev/null; }
kill -INT -- -$L; sleep 4; kill -TERM -- -$L 2>/dev/null; wait $L 2>/dev/null
if [ -n "$TEACH_AT" ]; then
  NEW=$(ls -t "$DES_DIR" 2>/dev/null | head -1)
  if [ -n "$NEW" ] && [ "$NEW" != "$BEFORE" ]; then cp "$DES_DIR/$NEW" "$OUT/desired.yaml"; echo "taught: $OUT/desired.yaml"
  else echo "TEACH FAILED: see $OUT/launch.log"; fi
fi
python3 - "$OUT/poses.csv" <<'EOF'
import sys, numpy as np, pandas as pd
d = pd.read_csv(sys.argv[1]); v = d[d.valid == 1]
print(f"frames {len(d)}, valid {100 * len(v) / max(len(d), 1):.1f} %")
if len(v):
    t = 1e3 * v[['tx', 'ty', 'tz']].values
    print(f"t mean [mm] {np.round(t.mean(0), 1)}   std [mm] {np.round(t.std(0), 3)}   marker {v.marker_side_px.mean():.0f} px")
EOF
echo "done: $OUT"
