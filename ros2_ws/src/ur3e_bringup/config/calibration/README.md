# Installed calibrations (used for robot motion)

| File | Content | Source | Validation |
| --- | --- | --- | --- |
| `ur3e_kinematics.yaml` | UR3e kinematic parameters of **our robot**, `hash: calib_3520686144007998162` | `ur_calibration` read from the controller at 192.168.1.102 on 30/11/2026 (`experiments/calibration/2026-11-30_ur_kinematics/`), byte-identical copy | The UR driver reports "Calibration checked successfully" with this file |
| `handeye_tool0_camera.calib` | Eye-in-hand `T_tool0_cam` (D435 colour optical frame): t = (−28.3, 65.6, 20.1) mm, rotation about 0.6° from identity | `experiments/calibration/2026-11-30_handeye/` (13 freedrive samples, 35 mm ArUco, factory intrinsics, REFINED) | `T_base_marker` spread 1.7 mm RMS; leave-one-out 1.9 mm RMS (2.9 max); rotation consistency 0.8–2.3° (limited by the 35 mm marker) |

Installed on 30/11/2026 with the user's approval. **Load them explicitly:** `ur3e_kinematics.installed_calibration_paths()`; there is no implicit fallback.

`preliminary/`: imported files from the teammate's branch. Both are **wrong for our setup**: the kinematics are from another robot, and the hand-eye is 88° off. Kept only for reference and synthetic tests (see `preliminary/PROVENANCE.md`).

To redo: the hand-eye after any change to the camera mount, and the kinematics if the robot is recalibrated. The intrinsics are still the D435 factory ones; our own ChArUco calibration is postponed.
