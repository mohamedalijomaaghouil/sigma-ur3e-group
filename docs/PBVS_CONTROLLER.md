# PBVS controller: first task (camera 200 mm above the ArUco marker)

Status (30/11/2026):
- The controller is imported and corrected (C1–C7).
- It is verified with synthetic closed-loop simulation and with a dry run on the real D435.
- **The robot has never been commanded.**
- Calibration values are **preliminary** (`ur3e_bringup/config/calibration/preliminary/PROVENANCE.md`).

Packages: `ur3e_control` (kinematics) and `ur3e_pbvs` (controller, adapter, simulation, dry run).
Experiments: `experiments/pbvs/2026-11-30_pbvs_synthetic/` and `experiments/pbvs/2026-11-30_pbvs_dry_run/`.

## 1. Task and conventions

The desired marker pose in the camera optical frame (x right, y down, z forward) is:
- `t* = [0, 0, 0.20] m`;
- `R* = diag(1, −1, −1)`, a rotation of π about x.

That means:
- marker x ∥ camera x;
- marker y ∥ −camera y;
- marker z, which points out of the marker, ∥ −camera z.

So the camera looks straight at the marker face from 200 mm, with the marker upright in the image (corner 0 top-left).

This is the same pose as:
- our desired-pose management (`ur3e_pbvs/config/desired_pose_200mm.yaml`, quaternion `[1, 0, 0, 0]`);
- the imported controller's target: normal `R[:,2] = [0, 0, −1]`, yaw `atan2(R10, R00) = 0`, depth `Z − Z*`.

Twist convention: the camera twist `[v; ω]` is the velocity of the optical-frame origin, expressed in the optical frame (`conventions.md`). The camera Jacobian `J_cam` maps `dq` to exactly this; this is verified by finite differences.

## 2. Selective import (source `origin/b0-b6-ur3e-jazzy-suite` @ `7dec497`)

| Imported file | Where it went | Changes |
| --- | --- | --- |
| `ur3e_velocity/ur3e_kinematics.py` (blob `5a6e82df`) | `ur3e_control/core/ur3e_kinematics.py` | C5 only |
| `servoing/ur3e_object_servo_controller.py` (blob `a492f6ed`) | `ur3e_pbvs/core/object_servo_controller.py` | C1–C4, C6, C7, optional coupled law (all marked in the code) |
| `ur3e_bringup/config/my_ur3e_calibration.yaml`, `ur3e_d435.calib` | `ur3e_bringup/config/calibration/preliminary/` | none (byte-identical; see `PROVENANCE.md`) |
| `servoing/test/test_ur3e_vision.py`: the object-servo tests | `ur3e_pbvs/test/test_pbvs_controller.py` (2 ported tests) | targets now carry the controller-clock stamp (C2) |
| `servoing/benchmark_step4_servo.py`: the closed-loop loop | `ur3e_pbvs/scripts/pbvs_sim.py` (rewritten around our measurement chain) | 35 mm marker, 200 mm, 60/100 Hz, latency, loss |

**Not imported:**
- `ur3e_ros_bridge.py`: it creates trajectory and velocity command publishers and a controller-switch client. The dry run reads `/joint_states` by joint name itself.
- Everything else in the B0–B6 suite.

**Kept unchanged:**
- the PBVS law;
- the IBVS and 2.5D modes (not used here);
- the camera Jacobian and the DLS solver;
- the speed clamp, acceleration ramp and joint-limit supervision.

## 3. Corrections

| # | Problem in the imported code | Correction |
| --- | --- | --- |
| C1 | In PBVS mode, ALIGNED only tested pixel centring, depth and yaw. **A tilted marker could be reported ALIGNED** (test `test_original_criterion_missed_tilt`). | ALIGNED also requires the tilt (marker normal vs optical axis) to be within tolerance. In PBVS the lateral criterion is metric (`deadband_xy_m`). |
| C2 | The target stamp was the construction time, so stale poses were never rejected. | The target stamp is the **image stamp**. A target older than `max_target_age_s` (0.10 s), or stamped in the future (clock mismatch), counts as lost. **An explicit invalid status drops the pose immediately** (`MeasurementBuffer`), and a late, older pose is ignored. |
| C3 | Joint-state freshness was not checked. | `joint_stamp` older than `max_joint_age_s` (0.05 s) triggers a controlled stop. |
| C4 | On target loss the controller ramped down but **forced zero at the watchdog timeout**: a velocity jump (12°/s at 25°/s² needs 0.48 s; the timeout was 0.3 s). | A **controlled stop** decelerates at the configured acceleration limit until zero, so the time to stop is bounded by v_max / a_max and there is no jump. An **emergency stop** (`emergency_stop()`, or non-finite joints) gives immediate zero. `watchdog_timeout_s` is kept only for API compatibility. |
| C5 | Calibration was loaded at import, with a **silent fallback** to hard-coded values. | Calibration loads explicitly with `load_calibration(kinematics, handeye)`, which logs its sources and raises on a missing file or key. No fallback values remain. |
| C6 | The desired pose was hard-coded. | It comes from our desired-pose management. The adapter accepts only the canonical `t* = (0, 0, z*)`, `R* = diag(1, −1, −1)`; a taught pose needs a full rotation error, which comes later. |
| C7 (found in simulation) | Noise at the tolerance edge caused **ALIGNED/TRACKING chatter** (start/stop bursts). | Hysteresis: once ALIGNED, the controller leaves only when an error exceeds `realign_factor` (2) × its tolerance. `realign_factor = 1` gives the original behaviour. |

**Clocks:** `now`, the image stamps and the joint-state stamps are all ROS time in the node and simulated time in the simulation. The RealSense driver and the UR driver both stamp with the ROS clock.

## 4. The two PBVS laws

- **Original (baseline):**
  - `v = λ (t − t*)`;
  - `ω_xy = λ (z_cam × z_des)`, where `z_des` is the marker normal flipped;
  - `ω_z = λ · yaw`.
  - Each term reduces its own error, but `ω × t` is not compensated: rotating the camera moves the marker sideways in the image.
- **Coupled (experimental, `pbvs_coupling: true`):** the textbook PBVS law with `e = (t − t*, θu)`, where `θu` is taken from `R* Rᵀ`:
  - `v = λ (t − t*) − λ t × θu`;
  - `ω = −λ θu`.
  - For a still marker, `dt/dt = −λ (t − t*)`: the marker centre moves in a straight line in the camera frame.

## 5. Verification

- **FK** `base_link → tool0` equals the official Humble `ur_description` chain built with `xacro` from the same calibration file, to 2e-16 m over 9 configurations. The same comparison against the default UR3e kinematics shows a 1 mm difference, so the test is sensitive.
- **Jacobians:** the tool0 Jacobian and the camera Jacobian match finite differences (tolerance 1e-5).
- **Signs:** for both laws, the twist has the expected sign for marker right, marker up, marker too far, and yaw. Integrating the camera twist converges to ALIGNED inside the tolerances for translation, pure tilt (x and y), pure yaw and combined errors.
- **Synthetic closed loop:** see `experiments/pbvs/2026-11-30_pbvs_synthetic/notes.md`.
- **Tests:** `ur3e_control` has 31; `ur3e_pbvs` has 34, including the two ported tests and the dry-run "no command interface" test.

## 6. Parameters (`ur3e_pbvs/config/pbvs.yaml`, preliminary)

| Parameter | Value |
| --- | --- |
| Gain λ | 0.8 s⁻¹ |
| Joint speed limit | 12°/s |
| Joint acceleration / stopping deceleration | 25°/s² |
| DLS damping | 0.045 |
| ALIGNED tolerances | 2 mm lateral, 2 mm depth, 1° tilt, 1° yaw |
| Hysteresis factor | 2 |
| Maximum target age | 0.10 s |
| Maximum joint-state age | 0.05 s |
| Control rate | 100 Hz |

## 7. Hardware checks of 30/11/2026

- **Kinematics file:** the UR driver reports it does **not** match our robot.
- **Hand-eye:** inconsistent, with a 131 mm / 19° spread of `T_base_marker`. A diagnostic estimate is 93° away from the file. **The preliminary hand-eye must not be used for motion.**
- **Joint limits:** J6 sits at about −500° (unlimited wrist 3), outside the imported ±350° table, so the controller reports `SAFETY_LIMIT`. Correction C8 is proposed, not applied.

Details: `experiments/pbvs/2026-11-30_pbvs_dry_run/notes.md`.

## 8. Before commanding the robot

State on 01/12/2026:

1. **Hand-eye calibration:** done 30/11 with the current mount (samples 1–13, leave-one-out 1.9 mm) and installed in `ur3e_bringup/config/calibration/`.
2. **Kinematic calibration:** read from our robot with `ur_calibration` and installed. The servo refuses `preliminary/` files.
3. **Joint limits:** C8 applied (J6 unlimited, as in `ur_description`).
4. **Command path:** short trajectory pieces to `scaled_joint_trajectory_controller` (`pbvs_servo`). There is no velocity controller and no controller switch. Reviewed 01/12; fixes applied:
   - The External Control program and the active controllers are re-checked at every armed step. A pause on the pendant disarms, and play does not resume without re-arming.
   - The node handles SIGINT and SIGTERM itself, so it sends a stop piece on shutdown.
   - If the monitor exits for any reason, the whole launch shuts down (dead-man).
   - A startup crash (`self.guards` clashing with rclpy) is fixed.
5. **First motion, in steps.** Operator at the e-stop, pendant speed slider ~30 %, gain 0.4, 4 deg/s.

| Step | Start | Travel guard | Rotation guard | Session |
| --- | --- | --- | --- | --- |
| **A (current config)** | ~240 mm from the marker (40 mm to go), lateral < 10 mm, tilt/yaw < 5° | 0.06 m | 10° | 20 s |
| B (after A works) | ~280 mm (80 mm to go) | 0.10 m | 15° | 30 s |
| C (full approach) | free | 0.20 m | 45° | 60 s |

   Step A mainly confirms the signs and the hand-eye. If a sign is wrong, the robot moves at most 60 mm before the guard disarms it. Each step needs the previous one to have converged, with its log reviewed.

## 9. Command modes and hardware results (01/12/2026)

`pbvs_servo` sends its motion to `scaled_joint_trajectory_controller` in one of three ways (`command_mode` in `config/pbvs_servo.yaml`):

| Mode | What is sent | Result on the robot |
| --- | --- | --- |
| `stream` | a 0.1 s piece every 10 ms (topic) | **no motion**: every piece restarts from the measured state, which is at rest, and is replaced after ~3 ms of trajectory time at 30 % slider |
| `step` | one 0.5 s trajectory ending at rest (action), then re-measure | works, but stop-and-go: ALIGNED in 31.7 s (ez 146 → 2 mm) |
| **`blend`** (default) | every 0.4 s, a piece "cruise at the PBVS joint speed for 0.5 s, then decelerate to rest over 0.3 s" replaces the previous one | **smooth**: 4 of 6 sessions ALIGNED within ±2 mm; at speed within 0.5–1 s. If the node dies, the robot finishes the piece and stops by itself (≤ 0.65 s × speed per joint) |

**Hidden marker (`use_last_pose`).**
- The last measured pose is kept in the base frame (the cube is assumed static) and re-projected with the current joints, for up to `max_blind_s` (10 s).
- A new measurement takes over at once.
- Seen on hardware: 2.5 s hidden, still ALIGNED.

**Evidence:** `experiments/pbvs/2026-11-30_pbvs_first_trial/notes.md`.

**Open issue:** the robot can stop on a UR controller event (C100A4/A5) without the servo noticing. A "robot not following" guard is still to do.

**Self-collision check:** [COLLISION_MODEL.md](COLLISION_MODEL.md).
- The servo checks the current pose and +0.75 / +1.5 s ahead, 5 times a second, against the arm, the tool and the cube twin.
- Arming is refused, or the servo disarms, on a predicted collision or a silent checker.

**Run settings:** `run_servo.sh <name> servo_params:=<yaml>` runs with another settings file (for example a previous run's `pbvs_servo_used.yaml`) and copies it into the run folder.
