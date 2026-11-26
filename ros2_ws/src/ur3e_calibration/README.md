# ur3e_calibration

Calibration of the cell. Pure algorithms in `ur3e_calibration/core/` (NumPy, no ROS, unit-tested); ROS 2 nodes in `ur3e_calibration/nodes/`; offline tools in `ur3e_calibration/scripts/`.

Currently: **TCP pivot calibration** ([docs/TCP_CALIBRATION.md](../../../docs/TCP_CALIBRATION.md), lab steps in [docs/TCP_CALIBRATION_PROTOCOL.md](../../../docs/TCP_CALIBRATION_PROTOCOL.md)). Intrinsic and hand-eye calibration come later in this package.

| Entry point | Purpose |
| --- | --- |
| `flange_pose_recorder` (node) | Read-only: records `T_base_tool0` and, synchronised, `tool0_controller` from TF on Enter while the robot is moved by hand. Rejects moving, stale or invalid samples; stores which kinematic model TF used. Never commands the robot |
| `check_controller_fk` (offline) | Before the pivot sets: ROS FK (`tool0`) × active pendant TCP vs controller (`tool0_controller`), pose by pose |
| `estimate_tcp` (offline) | Pivot least squares; comparison with every named reference TCP (`OnRobot_Default`, `gripper_OnRobot`) on the same poses; leave-one-out and independent validation; automatic hardware checks; writes `tcp_result.yaml`, `metrics.json`, `residuals.csv` |

| Module | Content |
| --- | --- |
| `core/pivot.py` | Pivot calibration, residuals, leave-one-out, tool-point spread, comparison with a reference TCP |
| `core/rotations.py` | Rotation vector / quaternion (x, y, z, w) / matrix conversions |
| `core/tcp_io.py` | Pose set, config (named reference TCPs, pointer offset and its uncertainty) and result files; measurement checks |
| `core/capture.py` | Capture rules of the recorder (stillness, freshness, synchronised optional controller frame), without ROS |
| `core/pivot_synthetic.py` | Synthetic pivot poses with known tool point and noise (tests only) |

Tests: `cd ros2_ws/src/ur3e_calibration && python3 -m pytest test` (or `colcon test --packages-select ur3e_calibration`).
