# TCP calibration (end effector)

**Status (26/11/2026).**
- The method is chosen.
- The software is implemented and validated **offline on synthetic data only**. An independent review on 26/11/2026 approved the formulation and the synthetic evidence.
- The PolyScope TCP values have been read (§2.2).
- **No physical calibration has been done yet.**

Work package: WP6 (graded step S2, "gripper TCP calibration"). Package: `ros2_ws/src/ur3e_calibration`. Lab steps: [TCP_CALIBRATION_PROTOCOL.md](TCP_CALIBRATION_PROTOCOL.md).

**Approach.**
- **The question.** PolyScope holds two TCPs created for the gripper, `OnRobot_Default` and `gripper_OnRobot`. Which one, if either, is right?
- **The measurement.** We locate a physical tool point independently, by least-squares **pivot calibration** on TF poses. TF has to use the robot's factory kinematic calibration for this.
- **The comparison.** We compare both TCPs with that point on the **same, independent** pose sets.
- **What is estimated.** Only the TCP **position**. The orientation stays as configured, and the result says it was not estimated.

Rules:
- **Nothing changes the robot.** No tool here changes the robot configuration or the active TCP, and none moves the robot. Pose recording is read-only, and the arm is moved by hand (freedrive).
- **Nothing is invented.** Fields still to be read or measured are marked **TO READ** or **TO MEASURE**.
- **Synthetic and real data stay separate.** Synthetic values (the 170 mm default TCP of the synthetic experiment) are never mixed with real ones. Pose files carry `source: robot` or `source: synthetic`, and the estimator refuses to mix them.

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
| PolyScope TCPs | `OnRobot_Default`, `gripper_OnRobot` (§2.2) | PolyScope, reported 26/11/2026 |
| Active TCP on the pendant | **TO READ** | pendant |
| OnRobot URCap version, PolyScope version, robot serial | **TO READ** | pendant |
| Factory kinematic calibration file | **TO EXTRACT** (protocol step 2) | `ur_calibration` |
| ROS 2 driver for the 2FG7 | open (Q3); not needed for this calibration | — |

## 2. Frames and reference TCPs

### 2.1 Frames

| Frame | Meaning | Used here |
| --- | --- | --- |
| `base_link` | ROS robot base (REP 103) | no |
| `base` | UR controller base (= PolyScope "Base"), `base_link` rotated by π about z | parent of every recorded pose |
| `flange` | Flange with ROS-Industrial axes (x out of the flange), same origin as `tool0` | no |
| `tool0` | Tool flange with UR axes (z out of the flange). **PolyScope TCPs are given relative to this frame.** Computed by `robot_state_publisher` from joint states and the URDF, so it is only as good as the kinematic parameters loaded (§2.3) | the flange pose `T_base_tool0` that the pivot uses |
| `tool0_controller` | Published by the UR driver (`tcp_pose_broadcaster`) from the controller's actual TCP pose: `T_base_tool0_controller = T_base_tool0 · T_active_TCP`, computed with the controller's calibrated kinematics | cross-check only (§2.3) |
| `gripper_tcp` | Our TCP, child of `tool0`; set only after review (promotion to `ur3e_bringup/config/calibration/tcp.yaml`) | output |

**Applying the TCP only once.**
- `tool0_controller` already contains the active pendant TCP. Treating it as the flange and then adding a TCP applies the offset twice. The recorder and the pose files therefore **refuse** `tool0_controller` as the flange frame.
- Downstream code starts from `tool0` and applies `gripper_tcp` once.
- If a TCP is also set on the pendant, it must be exactly `gripper_tcp` ([conventions.md §7](conventions.md#7-one-consistent-robot-model)).

**Interpreting PolyScope values.**
- PolyScope shows the TCP as X, Y, Z (mm) and RX, RY, RZ (a rotation vector, in rad when the pendant is set to "rotation vector") relative to the tool flange. That is `tool0`.
- We store them in metres and radians.
- Whether we interpreted them correctly is not taken on trust. It is **checked on the robot**: with a TCP active, `inv(T_base_tool0) · T_base_tool0_controller` must equal that TCP for every pose (`check_controller_fk`, protocol step 4). A sign or axis error, a typo, or the wrong active TCP shows up as a constant offset.

### 2.2 Reference TCPs read from PolyScope

| Name | X (mm) | Y (mm) | Z (mm) | RX, RY, RZ (rad) | Validation status |
| --- | --- | --- | --- | --- | --- |
| `OnRobot_Default` | 0.00 | 0.00 | 132.60 | 0, 0, 0 | unknown |
| `gripper_OnRobot` | −2.41 | 2.77 | 146.95 | 0, 0, 0 | unknown |

Source: PolyScope Installation → General → TCP, reported 26/11/2026. Photos of the screens are **pending** (`media/pictures/`, see protocol step 1).

**Observations** (not yet explained, to check at the robot):
- The two TCPs differ by 14.35 mm along z and by 3.67 mm laterally.
- `gripper_OnRobot` is presumably the TCP computed for our custom fingertips, and `OnRobot_Default` the standard one. **TO CONFIRM.**
- The lateral offset of `gripper_OnRobot` (−2.41, +2.77) mm has no obvious reason for a symmetric gripper. Was it computed, taught, or typed in?
- Which physical point each TCP is meant to be (for example the centre between the fingertip ends) is **TO CONFIRM** from the 2FG7 manual or the URCap. Until then their `represents` field stays empty, and the estimator refuses to compare them (§2.4).

Diagram (schematic, not to scale): [media/diagrams/tcp_comparison.svg](../media/diagrams/tcp_comparison.svg).

These values are the real configuration. They are **not** the synthetic default TCP (0, 0, 170 mm) used in `experiments/tcp/2026-11-26_pivot_synthetic`.

### 2.3 Prerequisite: the robot's factory kinematic calibration

- **The problem.** Each UR arm leaves the factory with its own kinematic calibration, while `ur_description` holds the nominal UR3e model. TF `base → tool0` uses whatever parameters the driver was given. With the nominal model, the TF flange pose differs from the true one by an amount that changes with the joint configuration (typically a few millimetres). That error would go straight into the pivot estimate.
- **The fix**, done once per robot (protocol step 2):
  1. Extract the calibration with `ur_calibration`.
  2. Start the driver with `kinematics_params_file:=<that file>`.
  3. Check the driver log for a calibration-mismatch warning.
  4. Run `check_controller_fk` (protocol step 4).
- **What the check means.** The controller computes `tool0_controller` with its own calibrated kinematics. So:
  - if ROS FK uses the same parameters, `inv(T_base_tool0) · T_base_tool0_controller` equals the active TCP for **every** pose;
  - an offset that **changes** with the pose means the kinematics differ;
  - a **constant** offset means the TCP values or the active TCP are wrong.

  The preliminary limits are 0.5 mm on the position error, 0.5 mm on the pose-to-pose variation and 0.1° on the rotation.
- **How it is enforced.** The recorder needs the kinematics file and stores its SHA-256 in every pose file. Without the file it refuses to run unless `allow_nominal_kinematics:=true` is given for a dry run, and such data can never pass the hardware checks. The estimator refuses to mix pose sets recorded with different kinematic models.

### 2.4 Same physical point

A comparison is meaningful only if every candidate describes **the same physical point in the same frame**.

1. **Same frame.** Every value is in `tool0`: the PolyScope TCPs (§2.1) and the pivot estimate (from TF `base → tool0`, not from `tool0_controller`).
2. **Same point.**
   - Fingertips are not a point, so a **pointer pin** is gripped between them and its tip is held in a conical divot.
   - Its offset `p_tcp_pointer` is measured with a caliper from a stated physical point, `pointer.reference_point` (for example "centre between the fingertip ends"), in TCP axes. Both TCPs have zero rotation, so TCP axes are `tool0` axes.
   - Each reference TCP declares the point it is meant to be (`represents`). It is compared only if that equals `pointer.reference_point`. Alternatively, it can carry its own measured `pointer_tip_in_tcp_m`. Otherwise it is skipped, and the result says so.
   - For each compared TCP k, the predicted tip is `t_k + R_k · p_tcp_pointer`. The difference is `Δ_k = p̂_tool0_tip − (t_k + R_k · p_tcp_pointer)`.
3. **Pointer-offset uncertainty, given separately.** `pointer.tip_in_tcp_std_m` is the 1-σ per axis: the spread of at least 3 caliper readings plus placement. It is **not** part of the pivot fit. It is combined only when Δ is judged: `σ_comb = √(‖σ_tip‖² + ‖σ_pointer‖²)`, reported as `delta_over_sigma`. Without it, the hardware checks fail.

**Orientation.** Pivot calibration estimates only the position of a point. The orientation of the TCPs (zero rotation for both) is kept, marked "not estimated", until it is verified another way.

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
- **Conditioning and noise sensitivity.** These come from the saved, seeded Monte Carlo study [`experiments/tcp/2026-11-26_pivot_sensitivity_synthetic`](../experiments/tcp/2026-11-26_pivot_sensitivity_synthetic/notes.md): synthetic data, 300 trials per setting, 12 poses, noise 0.1 mm / 0.02° / 0.05 mm. It replaces an earlier study that was not saved.

  | Tilt = spin | Median condition number | Mean tip error | 95th percentile |
  | --- | --- | --- | --- |
  | ±3° | 66.6 | 1.61 mm | 2.98 mm |
  | ±10° | 20.0 | 0.48 mm | 0.90 mm |
  | ±30° | 6.6 | 0.16 mm | 0.31 mm |
  | tilt 30°, spin 45° (baseline) | 6.3 | 0.14 mm | 0.27 mm |

  The code warns when the condition number is above 20 or the rotation spread is below 20°. Both thresholds are preliminary. The same study also covers position noise, orientation noise, divot play and the number of poses.
- **Residuals.** `e_i = R_i p̂_tool0_tip + t_i − p̂_base_pivot` (the distance of each pose's tool point from the fitted pivot). RMSE = √(mean ‖e_i‖²).
- **Uncertainty.** σ² = ‖r‖² / (3n − 6) and Cov(x) = σ² (AᵀA)⁻¹. This assumes isotropic, independent noise and exact orientations. In the Monte Carlo study it tracks the empirical error to within about 10 %, but it is slightly optimistic when orientation noise dominates.
- **Leave-one-out.** Fit without pose i, then predict pose i. If the remaining poses are too few or rank deficient, that pose is skipped (NaN), and the number skipped is reported and fails the hardware check.

Code: `ur3e_calibration/core/pivot.py` (pure NumPy, no ROS), tests in `test/test_pivot.py`.

## 4. Validation metrics and checks

| Metric | Definition | Data |
| --- | --- | --- |
| `fit_spread_rms_mm`, `fit_max_mm` | RMS and max distance of the tool point from its centroid over the fit poses (for the pivot estimate this is the in-sample RMSE) | fit set |
| `loo_rmse_mm` | Leave-one-out prediction error. Detects outlier poses | fit set |
| `tip_std_mm` | Norm of the 1-σ uncertainty of `p_tool0_tip` | fit set |
| `condition_number`, `rotation_spread_deg` | Quality of the pose set | fit set |
| `validation_spread_rms_mm` | **Independent validation.** Spread of each candidate's tool point (pivot estimate, `OnRobot_Default`, `gripper_OnRobot`) over poses **not used in the fit**: other divot and/or other session. No fitting, so every candidate is judged under the same conditions | validation set(s) |
| `repeatability_mm` | Distance between the tool point refitted on the validation set and the fit-set one | validation set(s) |
| `delta_to_pivot_mm`, `delta_{x,y,z}_tcp_mm`, `delta_over_sigma` | Pivot estimate minus the reference TCP prediction (TCP axes), and its ratio to `σ_comb` | per reference |
| `position_vs_active_mm`, `max_position_error_mm`, `max_rotation_error_deg`, `max_position_deviation_mm` | Controller TCP (`tool0_controller`) vs ROS FK × active TCP, pose by pose | fit set |

**Independent validation is enforced.** The estimator refuses a validation set that:
- is the fit file;
- has the fit set's `session` and `pivot_id`; a repeat of divot A needs its own id, for example `A2`;
- contains a pose identical to a fit pose.

**Data acquisition is not validation.**
- `validation_level` gives the data source: `offline` for synthetic data, `hardware` for robot data.
- For robot data, `hardware_validation` is:
  - `checks_failed` if any automatic check fails;
  - `pending_review` if all pass.

  The estimator **never** writes "validated". The group sets that in `notes.md` and `progress.yaml` after review.
- The automatic checks are:
  - kinematics calibrated;
  - controller consistent with FK;
  - independent validation set present;
  - no solver warnings;
  - leave-one-out complete;
  - pointer uncertainty given;
  - at least one reference TCP compared.

**Decision rule (preliminary, fixed by the group after the first session).**
- A reference TCP is acceptable if its Δ is within the combined uncertainty (`delta_over_sigma` ≲ 2) and its validation spread is not clearly worse than the pivot estimate's.
- If neither is acceptable, find the cause first (pointer offset, wrong active TCP, finger configuration, kinematics) before proposing a value.
- The robot's TCP configuration is never changed automatically.

## 5. Software

| Tool | What it does |
| --- | --- |
| `ros2 run ur3e_calibration flange_pose_recorder` | Read-only. On Enter: reads TF `base → tool0` twice, 0.3 s apart. Keeps the pose only if the robot did not move (< 0.2 mm, < 0.05°), TF is fresh (< 0.5 s) and the values are finite with a unit quaternion. Reads `base → tool0_controller` at the **same stamp** as the kept flange sample, or within 20 ms of it. The controller frame is optional: if unavailable, the pose is kept without it and a warning is printed (`-p require_controller:=true` rejects it instead). Stores the kinematics file hash. Writes the pose file after every pose. `u` = undo, `q` = quit |
| `ros2 run ur3e_calibration check_controller_fk` | Offline. FK consistency check (§2.3) on any recorded poses; exit code 0 only if consistent |
| `ros2 run ur3e_calibration estimate_tcp` | Offline. Pivot calibration, comparison with each reference TCP, leave-one-out, independent validation, controller check, automatic checks. Writes `tcp_result.yaml`, `metrics.json`, `residuals.csv` |
| `config/tcp_pivot_template.yaml` | Experiment configuration to copy: hardware, PolyScope reference TCPs, active TCP, pointer offset and its uncertainty, divots, solver thresholds |

Exact commands, in order: [TCP_CALIBRATION_PROTOCOL.md](TCP_CALIBRATION_PROTOCOL.md). Tests: `cd ros2_ws/src/ur3e_calibration && python3 -m pytest test` (no ROS needed; 42 tests).

## 6. Files

```text
experiments/tcp/<YYYY-MM-DD>_<name>/
  config.yaml        hardware, reference TCPs as read, active TCP, pointer offset + uncertainty, divots
  poses_K.yaml       FK consistency poses (any poses, no divot), source: robot
  poses_A.yaml       fit set (flange poses + tool0_controller + kinematics hash)
  poses_B.yaml       independent validation set (other divot and/or other session)
  tcp_result.yaml    candidate calibration (status: candidate, hardware_validation), position only
  metrics.json       dashboard (subsystem tcp): pivot = primary, each reference TCP and the controller = reference
  residuals.csv      per-pose residuals and leave-one-out errors (mm)
  notes.md           what was done, observations, decision (written by the team)
```

Pose files hold SI positions and quaternions (x, y, z, w) of `T_base_tool0`, with `source: robot` or `source: synthetic`, and, for robot data, `kinematics: {model, params_file, sha256, robot_hash}`.

**Promotion.** After review by the group, an accepted result is copied by hand to `ros2_ws/src/ur3e_bringup/config/calibration/tcp.yaml`. Nothing is promoted automatically, and no tool touches the PolyScope TCPs.

## 7. Evidence so far

| Evidence | Kind | Where |
| --- | --- | --- |
| Pivot pipeline recovers a known 1.8 mm offset to 0.11 mm | **synthetic** | [`experiments/tcp/2026-11-26_pivot_synthetic`](../experiments/tcp/2026-11-26_pivot_synthetic/notes.md) |
| Sensitivity, rank and conditioning | **synthetic** | [`experiments/tcp/2026-11-26_pivot_sensitivity_synthetic`](../experiments/tcp/2026-11-26_pivot_sensitivity_synthetic/notes.md) |
| Independent review of the formulation, tests and synthetic evidence (26/11/2026) | review | `tcp_calibration_review.zip` (outside the repository) |
| PolyScope TCP values | real configuration, read on the pendant | §2.2; photos pending |
| Physical pivot calibration and comparison with the PolyScope TCPs | — | **pending** (protocol) |

Report: [`reports/step2/tcp_calibration/`](../reports/step2/tcp_calibration/main.tex).

## 8. Not done now (deferred)

- TCP orientation calibration.
- Alternative pivot solvers (for example the differential formulation, or robust or weighted least squares, which would also model orientation noise). They will be added only if real residuals show outliers or noise that linear least squares cannot handle.
- Automatic motion through pivot poses (never part of this work).
- Writing the TCP to the robot.
