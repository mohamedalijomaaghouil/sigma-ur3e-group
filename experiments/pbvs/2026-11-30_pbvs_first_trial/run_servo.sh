#!/bin/bash
# Camera + ArUco pose + pbvs_servo (DISARMED at start) + pbvs_monitor. Needs run_ur_driver.sh running.
#   bash run_servo.sh <name> [servo_params:=<yaml>]   writes run_<name>/{servo.csv, poses.csv, launch.log, pbvs_servo_used.yaml}
HERE=$(cd "$(dirname "$0")" && pwd); REPO="$HERE/../../.."
OUT="$HERE/run_${1:-1}"
source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
running() { pgrep -af "$1" | grep -v -e "bash -c" -e pgrep; }
running "realsense2_camera_node|lib/ur3e_pose_estimation/aruco_pose_estimator|lib/ur3e_pbvs/" > /dev/null && { echo "camera/pose/PBVS node already running"; exit 1; }
rm -rf "$OUT"; mkdir -p "$OUT"; SID=""
stop_all() { trap - EXIT INT TERM; [ -z "$SID" ] && return
  for sig in INT TERM KILL; do pkill -"$sig" -s "$SID" 2>/dev/null; for i in $(seq 1 16); do pgrep -s "$SID" >/dev/null || break; sleep 0.5; done
    pgrep -s "$SID" >/dev/null || break; echo "still running after SIG$sig"; done; echo "camera, pose, servo and monitor stopped"; }
trap stop_all EXIT INT TERM
PARAMS="$REPO/ros2_ws/src/ur3e_pbvs/config/pbvs_servo.yaml"
GEOM=""
for a in "${@:2}"; do case "$a" in servo_params:=*) PARAMS="${a#servo_params:=}";; monitor_geometry:=*) GEOM="${a#monitor_geometry:=}";; esac; done
cp "$PARAMS" "$OUT/pbvs_servo_used.yaml"                     # exact settings of this run
setsid ros2 launch ur3e_bringup pbvs_servo.launch.py log_path:="$OUT/servo.csv" pose_log_path:="$OUT/poses.csv" \
  servo_params:="$OUT/pbvs_servo_used.yaml" monitor_geometry:="$GEOM" > "$OUT/launch.log" 2>&1 &
sleep 1; SID=$(ps -o sid= -p "$(running "pbvs_servo.launch.py log_path:=$OUT" | tail -1 | cut -d' ' -f1)" | tr -d ' ')
# startup check (30/11 rehearsal: the servo had crashed but this line still said "started")
for i in $(seq 1 30); do grep -q "PBVS servo ready, DISARMED" "$OUT/launch.log" && break
  grep -q "\[pbvs_servo-[0-9]*\]: process has died" "$OUT/launch.log" && break; sleep 0.5; done
if grep -q "PBVS servo ready, DISARMED" "$OUT/launch.log" && running "lib/ur3e_pbvs/pbvs_servo" > /dev/null; then
  echo "servo running, DISARMED; arm from the monitor window (SPACE)"
else echo "!! pbvs_servo did not start: stopping. See $OUT/launch.log"; exit 1; fi
while running "lib/ur3e_pbvs/pbvs_monitor" > /dev/null || [ $SECONDS -lt 20 ]; do sleep 1; [ -n "$DURATION" ] && [ $SECONDS -ge "$DURATION" ] && break; done
stop_all; echo "recorded: $OUT"
