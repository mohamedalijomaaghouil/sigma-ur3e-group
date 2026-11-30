source /opt/ros/humble/setup.bash; source ~/sigma-ur3e-group/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
SP=$(cd "$(dirname "$0")" && pwd)
for P in 960,540,60 640,480,60; do
  setsid ros2 launch ur3e_bringup camera.launch.py color_profile:=$P > $SP/diag_cam.log 2>&1 &
  L=$!
  for i in $(seq 1 40); do grep -q "RealSense Node Is Up" $SP/diag_cam.log && break; sleep 0.5; done; sleep 3
  echo "== $P (RMW: ${RMW_IMPLEMENTATION:-default rmw_fastrtps_cpp})"
  python3 $SP/count_sub.py reliable 1
  python3 $SP/count_sub.py best_effort 1
  kill -INT -- -$L; sleep 4; kill -TERM -- -$L 2>/dev/null; wait $L 2>/dev/null
done
