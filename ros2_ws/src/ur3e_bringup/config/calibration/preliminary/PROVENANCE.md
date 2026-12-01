# Preliminary calibration files (NOT validated for this robot / camera mount)

Status: **preliminary**. Used only for synthetic tests and the PBVS dry run until their hardware provenance and accuracy are confirmed. Code that loads them must say so (`ur3e_control.core.ur3e_kinematics.load_calibration` logs the paths; there is no silent fallback).

| File | Content | Source | md5 |
| --- | --- | --- | --- |
| `my_ur3e_calibration.yaml` | UR3e kinematic parameters (ur_calibration format: per-joint x, y, z, roll, pitch, yaw), `hash: calib_17631885210451909560` | teammate branch `origin/b0-b6-ur3e-jazzy-suite`, commit `7dec497` (file last changed in `426c388`), blob `3530a127` | `40a52f80f1eee3b5c760866988ff2502` |
| `ur3e_d435.calib` | Eye-in-hand hand-eye `tool0 -> camera_color_optical_frame` (easy_handeye2 format): t = (70.36, −37.86, 30.92) mm, q = (−0.00624, −0.00065, 0.69415, 0.71981) ≈ 87.9° about tool0 z | same commit, blob `6266e4c4` | `299f1d824c9a60cd08ba298a74646f53` |

Copied byte-for-byte on 30/11/2026 (`git show`), not edited.

## What is known about their origin

- Both files are **byte-identical** to `~/industrial-bin-picking-main/{my_ur3e_calibration.yaml, ur3e_d435.calib}` dated 03/05/2026 (earlier project). They are **not** new measurements for the current setup.
- The kinematic hash must be compared with the calibration extracted from our robot (`ur_calibration`, see `docs/TCP_CALIBRATION_PROTOCOL.md`, step 2). Until then the link offsets are unconfirmed for this robot.
- The hand-eye was computed for the camera mount of May 2026. Whether the current D435 mount on the flange is the same is **unknown**. A rotation error here mixes the camera velocity axes, so it is the main risk once the robot is commanded.

## Checks before any robot motion

1. Kinematics: compare the hash / parameters with `ur_calibration` output from our robot.
2. Hand-eye consistency (no robot command): in the PBVS dry run, move the arm by hand (freedrive) to 3–4 poses seeing the same still marker; `T_base_marker = FK(q) · T_tool0_cam · T_cam_marker` must stay constant. Its spread bounds the combined kinematics + hand-eye error.
3. A proper hand-eye calibration (WP5) replaces `ur3e_d435.calib` once done; validated files are then promoted to `../` (not this folder).

## Checks done (30/11/2026)

- **Kinematics: NOT this robot.** The UR driver, connected to our UR3e (192.168.1.102), reported that the robot's calibration does not match `calib_17631885210451909560`.
- **Hand-eye: NOT the current mount.** In the PBVS dry run with the robot moved by hand to 4 poses around a still marker, `T_base_marker` spread **131 mm / 19°**. A diagnostic estimate from those poses differs from this file by **93°** (about tool z). See `experiments/pbvs/2026-11-30_pbvs_dry_run/notes.md`.
- These files must **not** be used to command the robot. Keep them only for synthetic tests until replaced by WP5 (hand-eye) and `ur_calibration` (kinematics).
