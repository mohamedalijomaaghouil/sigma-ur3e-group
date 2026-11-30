#!/bin/bash
# Static D435 session for the pose pipeline (camera + pose node only; no robot).
# Usage (repo root): bash experiments/pose_estimation/2026-11-30_aruco_pose_d435/run_session.sh <out_dir> <duration_s> [teach_at_s]
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$1; DUR=${2:-60}; TEACH=${3:-}
mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source "$HERE/../../../ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
setsid ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60 marker_side_m:=1.0 \
   pose_params:="$HERE/unit_marker_params.yaml" compare_method:=iterative log_path:="$OUT/poses.csv" > "$OUT/launch.log" 2>&1 &
L=$!
for i in $(seq 1 40); do grep -q "RealSense Node Is Up" "$OUT/launch.log" && break; sleep 0.5; done
sleep 5
CAM=$(pgrep -f realsense2_camera_node | head -1); POSE=$(pgrep -f "lib/ur3e_pose_estimation/aruco_pose_estimator" | head -1)
if [ -n "$TEACH" ]; then (sleep "$TEACH"; ros2 service call /aruco_pose_estimator/teach_desired_pose std_srvs/srv/Trigger > "$OUT/teach_call.txt" 2>&1) & fi
python3 "$HERE/../../perception/2026-11-30_d435_rate_benchmark/monitor.py" "$OUT/monitor" "$DUR" "$CAM" "$POSE"
kill -INT -- -$L; sleep 4; kill -TERM -- -$L 2>/dev/null; wait $L 2>/dev/null
echo "session done: $OUT"
