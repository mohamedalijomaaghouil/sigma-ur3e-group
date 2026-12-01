# ur3e_pose_estimation

Target pose estimation for PBVS (Group B). Theory, conventions, checks and results: [docs/POSE_ESTIMATION.md](../../../docs/POSE_ESTIMATION.md).

Phase 1 (30/11/2026): **ArUco marker pose** — RGB → shared ArUco detection (`ur3e_perception.core`) → ordered corners → intrinsics (`camera_info`) → `SOLVEPNP_IPPE_SQUARE` (both solutions; `ITERATIVE` for comparison) → validity and ambiguity checks → current pose `T_cam_marker` and desired pose `T_camdes_marker`. The PBVS control law is **not** part of this package.

| Path | Content |
| --- | --- |
| `core/marker_model.py` | Marker frame, ordered 3D corners; the side length must be measured (no default) |
| `core/intrinsics.py` | `camera_info` → K, D for PnP; raw vs rectified; resolution and frame checks |
| `core/pnp.py` | IPPE_SQUARE and ITERATIVE through `solvePnPGeneric`, per-corner reprojection errors |
| `core/validity.py`, `core/estimator.py` | Checks (depth, reprojection, ambiguity, numeric, geometry, edge support, stale, order, jumps, duplicates, loss, calibration) and one `PoseResult` per image |
| `core/desired.py` | Desired pose: manual YAML or teach mode (averaging), file format, display-only difference |
| `core/filters.py` | Optional temporal filters (EMA, window, one-euro); default output is raw |
| `core/visualization.py`, `core/records.py` | Overlay and per-image CSV |
| `nodes/aruco_pose_estimator.py` | ROS 2 node |
| `scripts/pose_offline.py` | Same pipeline on recorded videos / images |
| `config/aruco_pose.yaml`, `config/desired_pose_manual_template.yaml`, `rviz/aruco_pose.rviz` | Parameters, manual desired-pose template, RViz view |

```bash
cd ros2_ws/src/ur3e_pose_estimation && python3 -m pytest -q test          # unit tests, no ROS
ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60 [rviz:=true]   # marker side 0.035 m from config/aruco_pose.yaml
ros2 service call /aruco_pose_estimator/teach_desired_pose std_srvs/srv/Trigger   # teach the desired pose
```
