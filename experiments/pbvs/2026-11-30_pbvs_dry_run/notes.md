# PBVS dry run on the real D435 (no robot command)

> **PHYSICAL camera, NO ROBOT COMMAND.** `pbvs_dry_run` publishes only on `/pbvs/dry_run/*`. A test enforces this (`ur3e_pbvs/test/test_dry_run_safety.py`), and it was checked live: no `/forward_velocity_controller/*` topic exists. The UR driver is not started.

## How to run

```bash
bash run_dry_run.sh <name> [pbvs_coupling:=true] [show_window:=false]   # window: q closes
```

- It starts the camera (640×480@60), the ArUco pose node with the 200 mm desired pose, and `pbvs_dry_run` at 100 Hz.
- It refuses to start if a camera, pose or PBVS node is already running.
- It stops everything reliably: INT, then TERM, then KILL for its own session.
- It writes `run_<name>/pbvs.csv` (per control step), `run_<name>/poses.csv` (per image) and `run_<name>/launch.log`.

## What the window shows

- **Status:** `ALIGNED`, `TRACKING_PBVS`, `WATCHDOG_DECEL` or `WATCHDOG_HOLD`, with the stop reason (`target_lost`, `target_stale`, `joints_stale`, `clock_mismatch`).
- **Poses:** current and desired, with translation, tilt, yaw and total orientation errors.
- **Computed camera twist** (mm/s, deg/s).
- **Joint velocities:** only with fresh `/joint_states`. Without them, the Jacobian uses a nominal q and dq is shown as n/a.
- **Timing:** perception, control and joint-state rates; pose age and joint-state age.
- **`T_base_marker`** with its spread (with joint states only). This is the hand-eye consistency check: move the arm by hand to 3–4 poses looking at the same still marker; the spread bounds the kinematic + hand-eye error. Press `r` to reset.

## Runs

| Run | Date | What | Result |
| --- | --- | --- | --- |
| `run_smoke` | 30/11/2026 | Headless, 16 s | Nodes: `/camera`, `/aruco_pose_estimator`, `/pbvs_dry_run`. Publishers only on `/pbvs/dry_run/{status, camera_twist, joint_velocities}`; no controller topic. Calibration logged as PRELIMINARY; desired pose t* = [0, 0, 200] mm, R* = diag(1, −1, −1) loaded and checked. Control at 100.0 Hz; status `WATCHDOG_HOLD / target_lost`. **The camera was not detected** ("No RealSense devices were found"; the D435 was no longer on USB), so there is no pose yet. The run also revealed a launch-argument leak: the included pose launch's `log_path` overrode ours, so both nodes wrote to one file. Fixed with a scoped `GroupAction`, checked in a second headless run (separate files, 761 control rows in 7.6 s), and the run folder was deleted. |

| `run_live1` | 30/11/2026 | With window, 119 s. Robot still (camera on the flange), cube on the table about 320 mm away, moved and covered by the operator. No joint states (nominal q). | See below |
| `run_headless1` | 30/11/2026 | Window off, 28 s, cube still | Control 100.00 Hz (dt max 19 ms); pose age median 37.9 ms, max 81 ms; **no stale stop**; 100 % `TRACKING_PBVS` |
| `run_window2` | 30/11/2026 | Window on after the fix, 32 s, cube still | Control 98.8 Hz (dt max 30 ms); pose age median 38.6 ms, p95 58 ms; stale: 2 blips of 0–20 ms (ages 107–113 ms) plus one during the scripted shutdown |

Raw CSVs are in `data/pbvs/2026-11-30_pbvs_dry_run_runs/` (not in git). Reproduce: `python3 analyse.py run_<name>`, which writes `metrics.json` and `timeline.png`.

### run_live1: results

- **Rates:**
  - perception 59.3 Hz, 96.9 % valid images;
  - control 98.3 Hz;
  - pose age median 39 ms, p95 63 ms.
- **Twist vs error while tracking:** `vx/ex`, `vy/ey`, `vz/ez` and `ωz/yaw` all equal λ = 0.80, with correlation 1.000 and 100 % sign agreement. The image directions of the pose were checked in the quick live check (marker right → x+, down → y+, closer → z−).
- **Target loss** (4 events; the marker was covered or became unreadable: `target_not_found`, `reprojection_rms_high`, `edge_support_low`, `pose_ambiguous`):

| Event [s] | Invalid images | Stop (WATCHDOG) after the first invalid image | Twist during the loss | Tracking again after the last invalid image |
| --- | --- | --- | --- | --- |
| 74.96–76.02 | 63 | 40 ms | 0 | 42 ms |
| 77.95–79.71 | 106 | 31 ms | 0 | 57 ms |
| 84.94–85.02 | 6 | 23 ms | 0 | 59 ms |
| 94.85–95.40 | 34 | 31 ms | 0 | 47 ms |

  The stop delay is pose-node latency (about 20 ms) plus the next control tick: an invalid status drops the pose immediately, without waiting for the 100 ms timeout.
- **Finding: the window starved the pose subscription.** There were 28 short `target_stale` stops (3 s in total), with pose ages up to 238 ms, while the pose node kept producing valid poses every 17 ms. Cause: the same thread received the full-size overlay image reliably at 60 Hz and converted every frame.
  - Fix (display only): best-effort, keep the latest frame, convert only when drawing, draw at 20 Hz.
  - Checked with `run_headless1` (no stale) and `run_window2` (stale 2.6 % → 0.45 % of control steps; two blips just over 100 ms remain).
  - **Rule for the future command node: no GUI in the control process.**
- **ALIGNED was not reached live.** The marker stayed about 120 mm farther than 200 mm (`ez` from +41 to +122 mm), because the camera is fixed on the still robot and the cube sat on the table. Reaching ALIGNED needs robot motion, or the cube raised by about 120 mm.
- The twist shown is the controller's camera twist. Joint speeds would be capped at 12°/s; with no joint states they are not computed.

## With joint states (UR driver read-only, approved 30/11/2026)

The driver ran with `run_ur_state_only.sh 192.168.1.102`:
- `activate_joint_controller:=false`: every motion controller loaded but **inactive**, including `forward_velocity_controller` and the trajectory controllers;
- no External Control program, no controller switch;
- `/joint_states` at 500 Hz;
- `/forward_velocity_controller/commands` had **0 publishers** throughout.

Driver log: `run_handeye2/ur_driver_*.log`. It reports two things:
- **"The calibration parameters of the connected robot don't match the ones from the given kinematics config file."** So the preliminary `my_ur3e_calibration.yaml` (`calib_17631885210451909560`) is **not this robot's** calibration.
- Controller-box error code **C210A0** was logged on connection; check the pendant log.

| Run | What | Result |
| --- | --- | --- |
| `run_handeye1` | First run with joint states | Control loop fell to **59 Hz**: the window recomputed hand-eye statistics over up to 3000 poses at 20 Hz on the control thread. Fixed (10 Hz samples, last 600, statistics once per second) and restarted. |
| `run_handeye2` | 111 s; robot moved by hand (freedrive) to 4 still poses, cube still | Control 96.3 Hz, joints fresh (median age 2–17 ms). **Hand-eye consistency check: FAILED** (below). Status `SAFETY_LIMIT` 83 % of steps (below). |

### Hand-eye consistency (`python3 handeye_check.py run_handeye2` → `run_handeye2/handeye_check.json`)

The robot rotated 13–56° between poses. 0–22 s is excluded: the cube was being repositioned while the robot stood still.

| Robot pose | Marker in base frame, PRELIMINARY hand-eye [mm] |
| --- | --- |
| A (camera 318 mm, J6 −531°) | (7.7, 147.3, 35.4) |
| B (431 mm, tilted 14°) | (20.8, 145.1, 5.3) |
| C (250 mm) | (38.1, 172.7, 50.2) |
| D (340 mm, J6 turned +54°) | (27.7, **329.1**, 38.0) |

- **Spread: 131 mm and 19°.** With correct kinematics and hand-eye it would be a few mm.
- **Diagnostic** `cv2.calibrateHandEye` on the same 4 poses (TSAI, PARK, HORAUD and DANIILIDIS all agree):
  - t ≈ (−13, 77, 68) mm;
  - rotation **93° away from the preliminary file** (yaw about tool z −5° instead of +88°; optical axis 3° from tool z);
  - with it, the spread drops to **9 mm / 1.5°**.
- **Conclusion:** the preliminary hand-eye does not fit the current camera mount; it is off by about 90° about the tool axis. Commanding PBVS with it would rotate every velocity command by about 90°, and the loop would not converge. This estimate is **not a calibration** (4 poses; kinematics not matching this robot) and is not used anywhere. **A proper hand-eye calibration (WP5) is required before any PBVS motion.**

### `SAFETY_LIMIT`: J6 outside the imported joint-limit table

- The imported controller limits every wrist joint to ±350° (`OBJECT_SERVO_SAFE_LIMITS_DEG`).
- The UR3e's wrist 3 rotates without limit, and the driver reported J6 = −531° to −477°.
- The supervision therefore zeroes any J6 velocity that goes further out, which here was most steps.
- **Proposed correction C8 (not applied; needs approval):** take the joint limits from the robot / `ur_description` `joint_limits.yaml` for ur3e, so J6 is unlimited (or wrap J6 for the limit check only).

## Next (each needs approval)

1. Hand-eye calibration (WP5) with the current mount, plus our robot's kinematic calibration (`ur_calibration`, read-only).
2. C8 joint limits.
3. Command path review (`forward_velocity_controller`, controller switch, no GUI in the control process), then a first motion at reduced speed and gain.
