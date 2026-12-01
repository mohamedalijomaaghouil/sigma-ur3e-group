# PBVS first trial on the UR3e (01/12/2026)

First closed-loop PBVS motions on the real robot: eye-in-hand D435 (640x480@60), ArUco cube (marker 35 mm), target pose
200 mm in front of the marker (`desired_pose_200mm.yaml`). Operator at the e-stop, pendant speed slider 30 %.

- **Scripts:** `run_ur_driver.sh` (driver, checks the kinematics), `run_servo.sh <name> [servo_params:=<yaml>] [monitor_geometry:=x,y,width]` (camera, pose, servo, monitor),
  `run_collision_model.sh` and `show_collision_model_rviz.sh` (body model, see `docs/COLLISION_MODEL.md`).
- **Per run, in git:** `pbvs_servo_used.yaml` (exact settings) and `metrics.json` (one entry per armed session).
  Plots: `run_step_1/timeline.png`, `run_blend_2/timeline.png`.
- **Raw logs, not in git (131 MB):** `data/pbvs/2026-11-30_pbvs_first_trial/<run>/{servo.csv, poses.csv}` on the dev laptop.
  To be copied to the shared Drive.

## Settings common to the motion runs

- Gain 0.4, joint speed ≤ 4 deg/s, joint acceleration ≤ 25 deg/s².
- `control_yaw: false`: the cube's yaw (~89°) was left as is, at the user's request.
- Guards: 0.20 m travel, 20° rotation, 60 s session, 0.15 m minimum marker distance.

## Runs

| Run | Command mode | Result |
| --- | --- | --- |
| `run_stepA_1`, `run_current_pose_1` | stream: a 0.1 s piece every 10 ms | **No motion** in 6 armed sessions (all hit the session timeout). The scaled trajectory controller restarts every piece from the measured state, which is at rest, and gets only ~3 ms into it (at 30 %) before the next piece replaces it. |
| `run_step_1` | step: one 0.5 s trajectory ending at rest, then re-measure | **ALIGNED** in 31.7 s: ez 146 → 2.0 mm, lateral ≤ 2.3 mm. Stop-and-go: 23 % of the time below 1 mm/s. |
| `run_blend_1` | blend, piece every 0.2 s | Smooth, but slow speed build-up (~8 s at ~1 mm/s). Session 1 hit the travel guard (started ~460 mm away); session 2 ALIGNED. |
| `run_blend_2` | blend, piece every 0.4 s | **4 of 6 sessions ALIGNED** within ±2 mm; at 50 % speed after 0.5–1 s. The 2 others hit the travel guard, as designed, because they started too far away. Marker hidden 1.6 s and 2.5 s: motion continued on the last seen pose and still aligned. |
| `run_vs_1` | blend, piece every 0.4 s (settings of `run_blend_2`) | **Pause on the pendant → immediate disarm** ("External Control program stopped/paused"): fix A confirmed on hardware. After re-arming: **ALIGNED** (0.8, 1.4, 0.6) mm in 24.9 s. SPACE pressed twice re-armed an armed servo (to make a no-op). |
| `run_vs_2` | blend + **self-collision check** (arm, tool, cube twin) | Session 1: travel guard (started ~280 mm away). Session 2: **ALIGNED** (0.6, 1.0, 1.8) mm in 15.1 s. Collision check stayed OK throughout (no predicted contact). |
| `run_vs_3` | blend + collision check; cube ~30 cm from the base | **4 sessions stopped by the collision check before any contact**: `collision predicted at +1.50 s: upper_arm_link/ur3e_tool`. PBVS was closing the elbow (−4 deg/s, elbow ≈ −95°) and the tool was folding back onto the upper arm. These are the regression cases in `docs/missions/kamil_collision_aware_qp.md`. Screen video (monitor + RViz) kept locally. |
| `run_vs_4` | blend + collision check; cube farther from the base | Session 1: travel guard after exactly 200 mm (started 237 mm away). Session 2: **ALIGNED** (−0.7, 1.8, 0.0) mm in 37.9 s, with **no collision stop**. Screen video (monitor + RViz, 106 s) kept locally. |
| `run_blend_3` | blend, piece every 0.4 s | The robot stopped at 14.5 s when the UR controller logged **C100A4 / C100A5** (text on the pendant log; not interpreted here). The program was re-sent at 19.6 s, but the robot never followed. **The servo stayed armed until the 60 s timeout**: see the open issue below. |

Hardware checks done the same day (robot motion approved by the user):
- Wrist 3 +2° through `passthrough_trajectory_controller`: moved 2.00° in 13.3 s, which is 4 s at 30 %.
- A single trajectory through `scaled_joint_trajectory_controller`: moved −2.00° after a fresh activation.
- Right after a (re)activation, one +2° goal reported success without moving, and another joint moved 0.2°. Not explained.

**Setup note (01/12/2026).**
- The UR driver failed once with `Failed to bind socket for port 50002 ... Address already in use`: another app's outgoing HTTPS connection had been given local port 50002.
- Fix: reserve the UR ports with `sysctl net.ipv4.ip_local_reserved_ports=50001-50004`. It is active now; to keep it after a reboot, also add it to `/etc/sysctl.d/60-ur-driver.conf`.

**Screen layout for recorded runs.**
- Monitor: `monitor_geometry:=0,30,805` (top left, beside the dock).
- RViz: `collision_model.rviz` window geometry, on the right.
- Videos are `.mp4` files, so git ignores them; they stay in the run folders on the dev laptop.

## Open issues

1. **The robot can stop without the servo noticing** (`run_blend_3`). Add a guard: commanded motion while the joints don't move for about 1 s → disarm (`robot_not_following`).
2. **The 0.2° jump at controller (re)activation:** watch for it, and avoid switching controllers just before arming.
3. **Yaw control is not tested on hardware yet** (`control_yaw: true` is the default again).
4. **SPACE while armed re-arms the servo** and resets its guards (`run_vs_1`). Make it a no-op.
5. **The committed defaults are back to the cautious step A** (0.06 m / 10° / 20 s). Loosen them with evidence.
