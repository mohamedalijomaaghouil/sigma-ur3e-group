# Hand-eye calibration, D435 on the UR3e flange (eye-in-hand), 30/11/2026

> **PHYSICAL data, NO ROBOT COMMAND.**
> - Robot moved by hand (freedrive); UR driver read-only (`activate_joint_controller:=false`, no External Control program).
> - Marker: ArUco DICT_4X4_50 id 0, 35 mm, on the still cube. Camera: 640×480@60, D435 factory intrinsics. Pose: `ippe_square_lm`.
> - FK uses **our robot's kinematic calibration**, read today with `ur_calibration` (`../2026-11-30_ur_kinematics/`, checksum `calib_3520686144007998162`; the driver confirmed "Calibration checked successfully").
> - **Status: CANDIDATE.** Not promoted to `ur3e_bringup/config/calibration/` yet.

## Procedure

`bash run_capture.sh` runs the UR driver (read-only), the camera, the pose node and `capture_handeye.py`:
- SPACE records 1 s;
- a sample is accepted only if every joint moved less than 0.02° and at least 75 % of the images gave a valid pose;
- the sample stores the median q and the averaged `T_cam_marker`.

`python3 solve_handeye.py [--samples …] [--tag …]` then solves:
- **Primary:** OpenCV TSAI, PARK, HORAUD, ANDREFF and DANIILIDIS.
- **Refined:** joint nonlinear least squares on (X, Z), soft-L1 loss.
- **Validation:** consistency of `T_base_marker = FK·X·T_cam_marker`, plus leave-one-out (LOO).

## Samples (17)

- 237–453 mm from the marker, tilt 2–42°, J6 from −477° to −172°.
- Robot rotation between samples: median 65°, max 174°.
- **Samples 14–17 were taken after the cube had been turned on the table.** With the new hand-eye, all four give the marker turned by **38.8° ± 0.2° about its normal** and its centre shifted by **16.2 ± 0.2 mm** relative to samples 1–13. Four independent robot poses agree on the cube's new pose within 0.4 mm / 0.4°, which is itself a check of the result. These four are excluded from the solve (the marker has to be still).

## Results (`metrics_*.json`, `handeye_result_*.yaml`, `residuals_*.png`)

| Selection | Best method | t [mm] | Rotation | Spread RMS / max | LOO RMS (max) |
| --- | --- | --- | --- | --- | --- |
| all 17 (invalid: cube turned; files `*_all17_INVALID_cube_moved*`) | REFINED | (−29.1, 65.2, 20.2) | — | 6.6 / 11.9 mm, 16.6° | 7.5 (13.4) mm, 17.7° |
| **1–13** (cube still) | REFINED | **(−28.3, 65.6, 20.1)** | yaw −0.35° about tool z, optical axis 0.57° from tool z | 1.66 / 2.62 mm, 2.30° / 6.37° | **1.93 (2.90) mm**, 2.55° |
| 1–4, 6–7, 10–12 (≤ 380 mm; chosen after seeing the data) | REFINED | (−27.6, 65.0, 19.5) | yaw −0.41°, axis 0.73° | 1.29 / 2.16 mm, 0.80° / 1.55° | 1.62 (2.64) mm, 0.98° |

- **Method agreement (1–13):**
  - TSAI, PARK and HORAUD: (−31.9, 64.6, 27.6) mm;
  - DANIILIDIS: (−31.6, 64.5, 24.0) mm;
  - ANDREFF fails (z = 145 mm, 40 mm spread);
  - REFINED has the best LOO.
- **Solutions 1–13 and 1–9 (near) differ by only 1.1 mm and 0.19°.** The rotation spread of 1–13 comes from the far samples 5, 8 and 9 (403–453 mm, marker about 47–55 px, residuals 2.5–6.4°): the orientation of a 35 mm marker at that size is the weakest measurement. Keep future samples at 230–380 mm and tilted 15–40°.
- **Compared with the preliminary file:** 88° apart in rotation. The preliminary file gave a 103 mm RMS (198 mm max, 48°) spread on these samples. It is confirmed wrong for this mount.

**Candidate hand-eye (1–13, no exclusion after seeing the data):**

`T_tool0_cam`: t = (−28.3, 65.6, 20.1) mm, quaternion (x, y, z, w) = (−0.00062, −0.00493, −0.00308, 0.99998).

The optical axis is parallel to the tool axis to within 0.6°, with the camera axes aligned with tool0. Expected accuracy: about 2 mm in position (LOO); in rotation, better than about 1° (methods agree on yaw within 0.4°).

**Criteria set beforehand:**
- **Translation (about 3 mm): met.**
- **Rotation (0.5°): not met by the consistency metric** (0.8–2.3° RMS). That metric is dominated by the marker-orientation noise of a 35 mm marker, not by X. For PBVS, a hand-eye error of this size is harmless: the simulation converged with a 5° / 5 mm error.

## Limits

- One session and one marker position.
- The FK of the hand-eye uses our robot's calibration, but the intrinsics are the D435 factory ones (our own ChArUco calibration is postponed).
- 13 valid samples; no independent target (for example a ChArUco board) yet.
