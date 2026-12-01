# Robot body model (self-collision)

**Status (01/12/2026).**
- **What works:** the UR3e arm, the OnRobot 2FG7 gripper and the D435 camera are modelled for self-collision checks, and the checks were verified offline.
- **Not yet:** the PBVS servo does not use the checks, and the table and the cell are not modelled.

## What is modelled

| Part | Geometry | Source |
| --- | --- | --- |
| UR3e links | URDF collision meshes, and the SRDF list of allowed (adjacent / never-touching) link pairs | `ur_moveit_config` / `ur_description` (nominal kinematics, ~1 mm from our calibration) |
| Gripper 2FG7 | Real meshes: body and stock fingers. Mesh frame = `tool0`: fingers open along x (parallel to the camera's long side, user 01/12/2026), body along +z | `ros2_ws/src/ur3e_control/meshes/onrobot_2fg7` ([PROVENANCE.md](../ros2_ws/src/ur3e_control/meshes/onrobot_2fg7/PROVENANCE.md), MIT). Checked against the [datasheet](https://onrobot.com/storage/datasheets/2fg7/datasheet_2fg7_v2.0_en.pdf) |
| Camera D435 | Box 25.05 × 90 × 25 mm, at **our hand-eye pose** (`handeye_tool0_camera.calib`) | `realsense2_description` `_d435.urdf.xacro` |

- The tool is attached to `tool0` as a single object (`ur3e_tool`), so it moves with the flange.
- It may touch `wrist_3_link`, `flange` and `tool0`; everything else counts as a collision.

**Not modelled:**
- the table and the rest of the cell;
- our custom fingertips (the stock fingers in the mesh are larger, so the model is conservative);
- the finger opening (fixed at the mesh's pose);
- any adapter plate between flange and gripper (TO MEASURE; assumed 0 mm);
- the camera bracket and the cables.

## Use

```bash
bash experiments/pbvs/2026-11-30_pbvs_first_trial/run_ur_driver.sh         # driver (provides /joint_states)
bash experiments/pbvs/2026-11-30_pbvs_first_trial/run_collision_model.sh   # move_group + tool; prints "current state: VALID"
bash experiments/pbvs/2026-11-30_pbvs_first_trial/show_collision_model_rviz.sh   # optional: view-only RViz
```

- Checks are made with `/check_state_validity` (group `ur_manipulator`); each takes about 40 ms.
- **The RViz config is view-only:** it has no MotionPlanning panel, so nothing in that window can plan or move the robot.
- The script unsets the VS Code snap's GTK variables, which otherwise make `rviz2` crash with a `libpthread` symbol error.

## Verification (01/12/2026, offline: nothing was sent to the robot)

Starting from the current pose, one joint was swept at a time (`/check_state_validity`):

| Check | Result |
| --- | --- |
| Current pose | valid |
| Elbow −40° | **collision: tool ↔ `upper_arm_link`** |
| Wrist 1 −40° | **collision: tool ↔ `upper_arm_link`** |
| Shoulder lift, wrist 2 (±180°) | no self-collision. The arm going into the table is **not** detected, because there is no table model |

## Next

1. **PBVS servo integration:** before each piece, check the state about 1.5 s ahead along the motion. Disarm on a predicted collision. Refuse to arm, or disarm, if the checker does not answer.
2. **Table and cell:** a box at the measured table height, relative to `base_link`.
3. **Later:** a proper cell description package (`ur3e_description`, decision D1), so that the tool is part of the URDF and SRDF instead of an attached object.
