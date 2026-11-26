# TCP calibration (end effector)

Status: method chosen on 26/11/2026; software implemented and validated on synthetic data; **no hardware measurement yet**.
Work package: WP6 (graded step S2, "gripper TCP calibration"). Package: `ros2_ws/src/ur3e_calibration`.

**Approach in one sentence.** We use the TCP computed automatically by the OnRobot URCap as our initial operational TCP. We check its **position** independently with a least-squares **pivot calibration** on the robot, and keep its **orientation** for now.

Rules:
- Nothing here changes the robot's active TCP or moves the robot. Pose recording is read-only, and the robot is moved by hand (freedrive).
- No value in this document was invented. Fields still to be read or measured are marked **TO READ** or **TO MEASURE**.

## 1. Hardware configuration

| Item | Value | Source |
| --- | --- | --- |
| Robot | Universal Robots UR3e | lab |
| Gripper | OnRobot **2FG7** | lab, 26/11/2026 |
| Connection | UR **tool connector** (tool flange I/O) | lab, 26/11/2026 |
| Finger mounting | **Wide** | lab, 26/11/2026 |
| Fingertips | Custom: width 18 mm, length 11 mm, height 39 mm | lab, 26/11/2026 (as entered in the OnRobot configuration) |
| OnRobot automatic TCP | Available | lab, 26/11/2026 |
| External Control URCap | Installed | lab, 26/11/2026 |
| OnRobot URCap version, PolyScope version, robot serial | **TO READ** | pendant |
| ROS 2 driver for the 2FG7 | open (Q3) | — |

## 2. Frames and the TCP definition

| Frame | Meaning |
| --- | --- |
| `base` | UR controller base (`base_link` rotated by π about z, see [conventions.md](conventions.md#5-frames)) |
| `tool0` | Tool flange. The UR pendant TCP is defined **relative to this flange**, and `tool0` in `ur_description` is the flange frame with zero TCP |
| `gripper_tcp` | Our TCP, child of `tool0`. Initially equal to the OnRobot default TCP |
| `tool0_controller` | Pose published by the UR driver from the controller. It is expected to include the **active pendant TCP**. **TO VERIFY**: if it does, it differs from `tool0` once the OnRobot TCP is active |

**Default TCP.** The OnRobot URCap computes the TCP from the gripper model, the mounting (wide) and the fingertip dimensions, and writes it into the installation (Installation → General → TCP).
- **TO READ**: the exact point OnRobot uses for the 2FG7, from the 2FG7 user manual or the URCap screen. For example, the centre between the fingertips at the fingertip end; this is only an example to confirm. Write it here: ________.
- **TO READ**: the TCP values on the pendant, position X, Y, Z (mm) and rotation vector RX, RY, RZ (rad). Copy them into the experiment `config.yaml` (`default_tcp`) in metres and radians, with a photo of the screen.

**Same physical point, same frame.** A comparison only means something if both methods describe the same point in the same frame:

1. **Same frame.** Both are expressed in `tool0`. The pendant TCP is relative to the flange; the pivot calibration uses `T_base_tool0` from TF, which comes from joint states and the URDF, not from `tool0_controller`.
2. **Same point.** Fingertips are not a point, so a **calibration pointer** is held in the divot: a pin with a sharp or rounded tip, gripped between the fingertips.
   - Its tip has a known offset `p_tcp_pointer` from the default TCP, expressed in the default TCP frame.
   - **TO MEASURE** that offset with a caliper, and record which surface you measured from.
   - The 2FG7 fingers close symmetrically, so the pin is centred in the closing direction. Placement along the finger width and the depth of protrusion are measured.
   - The comparison is then made between:
     - the pivot estimate of the pointer tip, `p_tool0_tip`;
     - the prediction from the default TCP, `t_tool0_tcp + R_tool0_tcp · p_tcp_pointer`.
   - Without a pointer, set `pointer.used: false` only if the pivoted point really is the default TCP point.
3. **Cross-check of the transcription.** The recorder also logs `tool0_controller`. `estimate_tcp` computes `inv(T_base_tool0) · T_base_tool0_controller`, which should equal the active pendant TCP, and compares it with the values typed into `config.yaml`. A mismatch means:
   - a typo,
   - another TCP is active, or
   - the driver behaves differently from what we expect.

   Resolve it before comparing anything.

**Orientation.** Pivot calibration estimates only the position of a point. The default TCP orientation is kept, marked "not estimated", until it is verified another way (later, e.g. with the camera or a taught alignment).

Relation to [conventions.md §7](conventions.md#7-one-consistent-robot-model): the pendant TCP is allowed only if it equals `gripper_tcp`. For now, `gripper_tcp` is the OnRobot default, so the two agree. If the group later replaces the TCP position with the pivot estimate, the pendant and ROS must be updated together, by hand, after review.

## 3. Pivot calibration: formulation

The tool point P is fixed in the flange frame at the unknown position `p_tool0_tip`. It is kept on a fixed point of the cell (a conical divot) at the unknown position `p_base_pivot`. For each recorded flange pose `T_base_tool0_i = (R_i, t_i)`, i = 1..n:

```
R_i · p_tool0_tip + t_i = p_base_pivot
```

Stacking the n poses gives a linear system with 3n equations and 6 unknowns:

```
[ R_1  −I ]                      [ −t_1 ]
[  ⋮    ⋮ ] · [ p_tool0_tip  ]  = [   ⋮  ]        A x = b
[ R_n  −I ]   [ p_base_pivot ]   [ −t_n ]
```

solved by linear least squares (`numpy.linalg.lstsq`, SVD).

- **Identifiability.** A has full rank 6 only if the orientations involve **at least two different rotation axes**. With rotations about a single axis u, the point is undetermined along u, and the code refuses the system as rank deficient.
- **Conditioning.** The error on `p_tool0_tip` is roughly the condition number of A times the measurement noise. In our synthetic study (12 poses, 0.1 mm noise) we found:

  | Tilts / spins | Condition number | Mean tip error |
  | --- | --- | --- |
  | ±3° | 66 | 1.4 mm |
  | ±10° | 20 | 0.43 mm |
  | ±30° / ±45° | 6 | 0.14 mm |

  The code warns when the condition number is above 20 or the rotation spread is below 20°. Both thresholds are preliminary.
- **Residuals.** `e_i = R_i p̂_tool0_tip + t_i − p̂_base_pivot` (the distance of each pose's tool point from the fitted pivot). RMSE = √(mean ‖e_i‖²). For a fixed tool point, the least-squares pivot point is the centroid of the tool points, so the RMSE equals the spread of the tool point around its centroid.
- **Uncertainty.** σ² = ‖r‖² / (3n − 6) and Cov(x) = σ² (AᵀA)⁻¹. This gives a 1-σ value for each coordinate of `p_tool0_tip`. It assumes isotropic, independent noise, so treat it as indicative only.
- **Comparison with the default TCP.** Δ = `p̂_tool0_tip − (t_tool0_tcp + R_tool0_tcp p_tcp_pointer)`, reported in `tool0` axes and in default-TCP axes (z = gripper approach axis), with its norm. The TCP position implied by the pivot is `p̂_tool0_tip − R_tool0_tcp p_tcp_pointer`, with the default orientation kept.

Code: `ur3e_calibration/core/pivot.py` (pure NumPy, no ROS), tests in `test/test_pivot.py`.

## 4. Validation metrics

| Metric | Definition | Data |
| --- | --- | --- |
| `fit_spread_rms_mm`, `fit_max_mm` | RMS and max distance of the tool point from its centroid over the fit poses. For the pivot estimate this is the residual RMSE, in-sample | fit set |
| `loo_rmse_mm` | Leave-one-out: fit without pose i, then predict pose i. Detects outlier poses (a tip that slipped out of the divot) | fit set |
| `tip_std_mm` | Norm of the 1-σ uncertainty of `p_tool0_tip` | fit set |
| `condition_number`, `rotation_spread_deg` | Quality of the pose set | fit set |
| `validation_spread_rms_mm` | **Independent validation.** Spread of each candidate tool point (pivot estimate and default TCP) over poses that were not used in the fit, recorded on another divot and/or another day. No fitting, so it is a fair comparison of both candidates under equal conditions | validation set(s) |
| `repeatability_mm` | Distance between the tool point fitted on the validation set and the one fitted on the fit set | validation set(s) |
| `delta_to_pivot_mm`, `delta_{x,y,z}_tcp_mm` | Pivot estimate minus default TCP prediction, in default-TCP axes | — |
| `position_vs_default_mm`, `rotation_vs_default_deg` | Controller TCP (`tool0_controller`) vs the values in `config.yaml` | fit set |

**Decision rule (preliminary, fixed by the group after the first session).** Keep the OnRobot default if
- Δ is within the measurement uncertainty: validation spread, pointer-offset uncertainty and repeatability; and
- the default TCP is not clearly worse than the pivot estimate on the validation set.

Otherwise, find the cause first (pointer offset, wrong TCP active, finger configuration) before proposing a change. The robot's TCP is never changed automatically.

## 5. Software

| Tool | What it does |
| --- | --- |
| `ros2 run ur3e_calibration flange_pose_recorder` | Read-only. On Enter, reads TF `base → tool0` and `base → tool0_controller` twice, 0.3 s apart. Keeps the pose only if the robot did not move (< 0.2 mm, < 0.05°) and TF is fresh (< 0.5 s). Writes the pose file after every pose. `u` = undo, `q` = quit. Refuses to overwrite an existing file unless `-p append:=true` |
| `ros2 run ur3e_calibration estimate_tcp` | Offline. Reads `config.yaml` and the pose files, runs the pivot calibration, then compares and validates. Writes `tcp_result.yaml`, `metrics.json` and `residuals.csv` |
| `config/tcp_pivot_template.yaml` | Experiment configuration to copy: hardware, default TCP (as read), pointer offset (as measured), divots, solver thresholds |

```bash
# robot side: UR driver running (joint_states + robot_state_publisher). Do NOT start the External Control program:
# without it, ROS cannot command the robot at all (joint states still stream over RTDE — TO VERIFY on our setup).
RUN=experiments/tcp/$(date +%F)_pivot_2fg7
mkdir -p $RUN && cp ros2_ws/src/ur3e_calibration/config/tcp_pivot_template.yaml $RUN/config.yaml   # then fill it in
ros2 run ur3e_calibration flange_pose_recorder --ros-args -p output_file:=$RUN/poses_A.yaml -p session:=$(basename $RUN) -p pivot_id:=A -p operator:=<name>
ros2 run ur3e_calibration flange_pose_recorder --ros-args -p output_file:=$RUN/poses_B.yaml -p session:=$(basename $RUN) -p pivot_id:=B -p operator:=<name>

# offline
ros2 run ur3e_calibration estimate_tcp --config $RUN/config.yaml --poses $RUN/poses_A.yaml --validation $RUN/poses_B.yaml --output-dir $RUN
```

Tests: `cd ros2_ws/src/ur3e_calibration && python3 -m pytest test` (no ROS needed).

## 6. Files

```text
experiments/tcp/<YYYY-MM-DD>_<name>/
  config.yaml        hardware, default TCP as read on the pendant, pointer offset as measured, divots
  poses_A.yaml       fit set (flange poses, + tool0_controller), source: robot
  poses_B.yaml       independent validation set (other divot and/or other day)
  tcp_result.yaml    candidate calibration (status: candidate), position only, orientation from the default TCP
  metrics.json       dashboard (subsystem tcp): pivot = primary, OnRobot default = reference, controller TCP = reference
  residuals.csv      per-pose residuals and leave-one-out errors (mm)
  notes.md           what was done, observations, decision (written by the team)
```

Pose files hold SI positions and quaternions (x, y, z, w) of `T_base_tool0`, with `source: robot` or `source: synthetic`. The estimator refuses to mix the two sources and sets `validation_level` from them: `hardware` for robot data, `offline` for synthetic data.

**Promotion.** After review by the group, an accepted result is copied by hand to `ros2_ws/src/ur3e_bringup/config/calibration/tcp.yaml`. Nothing is promoted automatically, and the pendant TCP is not touched by any tool.

## 7. Lab procedure (one session, about 1 h, two people)

Before:
- [ ] Divot A and divot B: conical holes (e.g. countersinks) in a rigid block clamped to the table, inside the workspace, at two different positions.
- [ ] Pointer pin, caliper, and a phone for photos and video.
- [ ] Copy `config.yaml` from the template into a new run folder.

At the robot:
1. Read and photograph:
   - the OnRobot configuration screen (2FG7, wide mounting, fingertip dimensions);
   - Installation → General → TCP (name, X, Y, Z, RX, RY, RZ).

   Note which TCP is **active**. Fill `default_tcp` and `hardware` in `config.yaml`.
2. Grip the pointer, centred. Measure `tip_in_tcp_m` with the caliper (3 readings) and photograph the measurement.
3. Start the UR driver only (no External Control program). Check TF: `ros2 run tf2_ros tf2_echo base tool0`.
4. Pivot set A: put the tip in divot A. For each of about 12 poses, a person moves the arm in freedrive with the tip kept in the divot, then lets go. The second person presses Enter.
   - Tilt ±20–30° in several directions and rotate about the tool axis (±45°).
   - Mind the joint limits and the gripper cable.
   - Redo a pose if the recorder rejects it.
5. Pivot set B: same on divot B (independent validation).
6. Optional: repeat set A at the end of the session to measure repeatability.

After:
- [ ] `estimate_tcp` on A (fit) with B as validation. Look at the warnings, `loo_rmse_mm` and any outlier pose in `residuals.csv`.
- [ ] Write `notes.md` (observations, limitations, proposed decision). Commit the run folder on `Taher`.
- [ ] Evidence: one `media/evidence/<date>_WP6_<name>.yaml` per item (status `draft`; the progress maintainer approves). Small pictures go in `media/`; videos go on the shared Drive (link in the record).

**Pictures and videos to collect** (for the dashboard and the S2 report):
- overview of the setup (robot, gripper, divot block);
- pendant: OnRobot configuration screen and TCP screen (values readable);
- pointer in the gripper, and the caliper measurement of its offset;
- close-up of the tip in divot A and divot B;
- short video of the pivot motion during set A;
- screenshot of the recorder terminal and of the `estimate_tcp` output.

## 8. Not done now (deferred)

- TCP orientation calibration.
- Alternative pivot solvers (e.g. the differential formulation, robust or weighted least squares). They will be added only if the residuals show outliers or noise that the linear least-squares estimate cannot handle.
- Automatic motion through pivot poses.
- Writing the TCP to the robot.
