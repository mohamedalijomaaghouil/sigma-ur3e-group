# Pose estimation for PBVS — phase 1: ArUco marker

**Status (30/11/2026).**
- The pipeline is implemented in `ros2_ws/src/ur3e_pose_estimation` (with `ur3e_geometry` and `ur3e_perception`).
- It is validated on **synthetic** images (ground truth) and on the **physical** D435 at 640×480@60, camera only.
- **Marker side: 35 mm** (outer edge of the black square, white margin excluded; measured 30/11/2026), set in `config/aruco_pose.yaml`. The first D435 run (`2026-11-30_aruco_pose_d435`) used a unit marker, so its translations are in marker sides (× 35 mm).
- The PBVS control law is out of scope here.

Related: [PERCEPTION.md](PERCEPTION.md) (detection, edge support), [conventions.md](conventions.md), [PBVS.md](PBVS.md).

```
RGB image → ArUco detection + edge support (ur3e_perception.core) → 4 ordered corners
          → K, D from camera_info → IPPE_SQUARE (2 candidates) → LM refinement of each candidate
          → validity and ambiguity checks → T_cam_marker (current) ; T_camdes_marker (desired)
```

## 1. Frames and conventions

| Item | Definition |
| --- | --- |
| Camera frame | `camera_color_optical_frame`: x right, y down, z forward (REP 103 optical) |
| Marker frame `aruco_marker` | Origin at the centre of the black square; x from corner 0 to corner 1; y from corner 3 to corner 0; z = x × y, out of the printed face, towards a camera that sees it |
| Marker corners (L = side of the black square, outer edge, **to measure**) | c0 (−L/2, +L/2, 0), c1 (+L/2, +L/2, 0), c2 (+L/2, −L/2, 0), c3 (−L/2, −L/2, 0). This is the OpenCV ArUco order and the order `SOLVEPNP_IPPE_SQUARE` requires |
| Current pose | `T_cam_marker`: p_cam = T_cam_marker · p_marker (pose of the marker in the camera frame). Inverse `T_marker_cam` = camera pose in the marker frame |
| Desired pose | `T_camdes_marker`: the same quantity in the desired camera frame `camera_desired`. At convergence, T_cam_marker = T_camdes_marker |
| Quaternions | x, y, z, w with w ≥ 0. Rotation errors as θu. Euler angles only on the overlay, labelled "display" |

## 2. Camera model (calibration integration)

- **Intrinsics.** They come from the existing `camera_info` representation (`ur3e_camera.core.camera_info_io`).
  - Default source: the `camera_info` topic (D435 factory values today; later the calibrated relay of WP3).
  - Alternative: a `camera_info` YAML file (`intrinsics_source: file`), for our future ChArUco calibration.
- **Compatibility checks, every image.**
  - The image size must equal the calibration size (`calibration_size_mismatch`).
  - The frame IDs must match (`calibration_frame_mismatch`).
  - Missing or non-finite intrinsics give `calibration_missing`.
  - An unsupported distortion model (fisheye) is refused.
- **Raw vs rectified: distortion is corrected exactly once.**
  - Raw image (our case): corners are in distorted pixels, and PnP receives K and D.
  - Rectified image (`image_is_rectified: true`): PnP receives P[:3, :3] and D = 0.
  - A unit test shows the failure modes: ignoring D, or undistorting the points *and* passing D, both bias the pose; applying it once is exact.
- The D435 factory `camera_info` reports zero distortion. This must be checked by calibration (WP3).

## 3. PnP

| Method | What it does | Role |
| --- | --- | --- |
| `ippe_square` | `solvePnPGeneric(SOLVEPNP_IPPE_SQUARE)`: closed-form solution from the plane-to-image homography; returns **two** candidates (the planar flip ambiguity) | Alternative |
| **`ippe_square_lm`** | The two IPPE candidates, **each refined by Levenberg–Marquardt** (`solvePnPRefineLM`) on the true reprojection error | **Primary (default)** |
| `iterative` | `solvePnPGeneric(SOLVEPNP_ITERATIVE)`: homography initial guess + LM; **one** solution | Comparison |

**Why LM refinement.**
- IPPE minimises an approximation of the reprojection error, not the error itself.
- On the D435 (30/11, cube almost face-on), the IPPE candidates left 0.19 px RMS, whereas the true minimum is 0.05 px.
- The two IPPE candidates, 6° apart, fitted equally well. Choosing between them made the orientation jump by about 3° (2.96° RMS over 21 s).
- After LM refinement, both candidates converge to one pose: 0.30° RMS, the same as ITERATIVE, and no false ambiguity.
- Unlike ITERATIVE, the refined pair still reveals a **genuine** ambiguity. Two distinct minima with similar errors are flagged; ITERATIVE silently returns one of them (synthetic, 1.25 m: rotation p95 ≈ 50° for both).

**Reprojection error.** It is computed identically for every method: e_i = ‖π(K, D, T · P_i) − u_i‖, giving per-corner errors and their RMS.

## 4. Planar ambiguity

A square seen in perspective admits two poses mirrored about the line of sight. When the marker is small, far or nearly face-on, both reproject almost identically.

Let r₁ ≤ r₂ be the RMS errors of the two candidates and Δθ the angle between their rotations.
- **Ambiguous** if Δθ > 3° (`ambiguity_same_pose_deg`) and r₂ < max(2 r₁, 0.3 px) (`ambiguity_ratio`, `ambiguity_abs_px`).
- **Policy when ambiguous**, in order:
  1. If a valid pose exists from less than 0.5 s ago, take the candidate closer to it (`ambiguity_resolved_by_history`).
  2. Otherwise, if Δθ ≤ 10° (`ambiguity_tolerance_deg`), accept the best candidate. The orientation error is then bounded by about Δθ, and a warning (`ambiguity_within_tolerance`) is reported.
  3. Otherwise the pose is **invalid** (`pose_ambiguous`).

The synthetic ambiguity map (corner noise 0.2 px) quantifies how often each happens, per distance and viewing angle.

## 5. Validity checks

Every image produces a new `PoseResult`. `T_cam_marker` is set **only if valid**. When invalid, nothing is published as a pose: no previous pose is ever reused. The best candidate is kept for diagnostics only.

| Check | Rule (preliminary defaults) | Reason string |
| --- | --- | --- |
| Target present / unique | From `TargetMonitor`: none → not found; two of the target ID → refused | `target_not_found`, `duplicate_target` |
| Loss and recovery | `recovered` flag; history forgotten after 0.5 s without a valid pose | warning `history_reset` |
| Stale / order | Image age ≤ 0.15 s; stamps strictly increasing | `stale_image`, `non_increasing_stamp` |
| Calibration | Present, same size and frame, supported model | `calibration_*` |
| Geometry | Smallest side ≥ 20 px; convex; side ratio ≤ 5; corner angles ≥ 20° | `marker_too_small`, `quad_*` |
| Numerics | Finite; R orthonormal with det 1 | `pose_not_finite`, `rotation_not_orthonormal` |
| Depth | All 4 corners ≥ 0.02 m in front of the camera | `corner_behind_or_too_close` |
| Reprojection | RMS ≤ 1.0 px and every corner ≤ 2.0 px | `reprojection_*` |
| **Edge support** (image evidence, independent of PnP) | ≥ 0.85: the fraction of samples along the worst edge showing dark border inside and white margin outside ([PERCEPTION.md](PERCEPTION.md), `quality.py`) | `edge_support_low` |
| Ambiguity | §4 | `pose_ambiguous` |
| Discontinuity | Jump from the last valid pose > v_max Δt + 1 cm, or > ω_max Δt + 5° (v_max 1 m/s, ω_max 180°/s); accepted after 3 consecutive consistent frames | `pose_discontinuity`, warning `relocked_after_jump` |

**Why not reprojection alone.** An occluder can move a corner along the marker's own edge while the 4 points still fit a square.
- In the synthetic occlusion study, reprojection caught 81 % of the bad poses (> 3 mm or > 2°), edge support 86 %, and both together 88 %, with **no** good pose rejected.
- From 10 % corner occlusion upwards, edge support caught 100 %.
- The temporal check is a third, independent cue.

## 6. Desired pose

| | How | Stored |
| --- | --- | --- |
| A. Manual | YAML: `expressed_as: camera_in_marker` (e.g. camera 0.20 m in front of the marker) or `marker_in_camera`; translation + quaternion or rotation vector. Template: `config/desired_pose_manual_template.yaml` | Converted to `T_camdes_marker` |
| B. Teach | `ros2 service call /aruco_pose_estimator/teach_desired_pose std_srvs/srv/Trigger`; collects 60 consecutive valid poses (≈ 1 s at 60 Hz); translation mean + Markley rotation mean (`ur3e_geometry.average_rotations`) | `desired_pose_<date>.yaml` under `desired_save_dir`; becomes active |

**Teach stability.**
- The test is on **drift**: the means of the first and second halves must agree (≤ 1 mm, ≤ 0.5°).
- The per-sample spread only has to stay plausible (≤ 2 mm, ≤ 2°).
- Near face-on, the per-frame orientation noise is around 1°; averaging removes it, whereas motion shows up as drift. A first rule, limiting the spread to 0.5°, wrongly refused a still camera on the D435.

**File contents.** The file stores:
- the conventions;
- `T_camdes_marker` and its inverse;
- the marker dictionary, ID and **side** (loading is refused if the node's marker side differs, because translations scale with it);
- the teach statistics;
- the calibration used, as metadata.

Files are never overwritten.

**Display-only difference.** Two quantities are shown:
- `|t − t*|`: the difference of the marker positions.
- camera offset `|t(T_cam_marker · T_camdes_marker⁻¹)|`: how far the camera is from the desired camera.

The camera offset contains a **lever arm**: distance × rotation difference. On the D435, 0.7° of marker orientation noise at ≈ 6.7 sides gave a camera offset of 0.08 sides, while `|t − t*|` was 0.002 sides. Orientation noise therefore enters a camera-frame PBVS translation error. A marker-centred error (t − t*) avoids this. The PBVS group should take this into account when choosing its error.

## 7. ROS 2 interface (proposed; not yet in architecture.md)

Node `aruco_pose_estimator`. It runs the shared detector in-process, so the separate `aruco_detector` node is not needed for PBVS.

| Topic / service | Type | Content |
| --- | --- | --- |
| `/perception/aruco/marker_pose` | `geometry_msgs/PoseStamped` | `T_cam_marker`, header = image header; **valid poses only**, raw |
| `/perception/aruco/marker_pose_filtered` | `PoseStamped` | After the optional temporal filter (`filter != none`) |
| `/perception/aruco/marker_pose_desired` | `PoseStamped`, latched | `T_camdes_marker`, `frame_id: camera_desired` |
| `/perception/aruco/pose_status` | `diagnostic_msgs/DiagnosticArray` | Every image: valid, reasons, warnings, reprojection, ambiguity, edge support, rate, processing time, image age, differences to the desired pose |
| `/perception/aruco/pose_debug_image` | `sensor_msgs/Image` | Overlay, computed only when subscribed |
| TF | — | `camera_color_optical_frame → aruco_marker` (valid poses), `aruco_marker → camera_desired` (static). For RViz only; controllers use the topics |
| `~/teach_desired_pose` | `std_srvs/Trigger` | Teach mode |

```bash
ros2 launch ur3e_bringup aruco_pose.launch.py color_profile:=640,480,60 [marker_side_m:=<override>] \
    [desired_pose_file:=<yaml>] [rviz:=true] [log_path:=<csv>] [compare_method:=iterative]
```

**Overlay contents:**
- corners and ID;
- current axes (thick when valid, thin when rejected);
- the desired marker pose, drawn as a dashed outline and thin axes where the marker will appear at the goal;
- current and desired translation and orientation;
- `|t − t*|`, camera offset and `|ΔR|`;
- reprojection RMS, ambiguity status, ratio and how it was resolved, edge support;
- rate, processing time and image age.

**RViz.** `rviz/aruco_pose.rviz` (fixed frame `aruco_marker`) shows the current camera and `camera_desired` frames and the overlay. Launching rviz2 from this VS Code terminal may fail because of the snap library conflict seen with `rqt_image_view`; use a normal terminal.

## 8. Temporal filtering (optional; the default output is raw)

| Filter | Static jitter: x / rotation (synthetic, `ippe_square_lm`, 0.15 px corner noise) | Lag on a 5 cm/s ramp | Cost |
| --- | --- | --- | --- |
| none | 0.054 mm / 0.69° | 0 | — |
| EMA α = 0.3 | 0.019 mm / 0.23° | 39 ms (theory (1−α)/α frames = 38.9) | 16 µs |
| window N = 5 | 0.020 mm / 0.24° | 33 ms (theory (N−1)/2 frames = 33.3) | 90 µs |
| one-euro (1 Hz, β_t 50, β_r 5) | 0.012 mm / 0.34° | 23 ms | 24 µs |

On the real static D435 sequence, filters did not reduce the plain-IPPE orientation jitter. That jitter was the switching between the two IPPE candidates, not noise, and LM refinement is the fix. All filters reset after a target loss.

## 9. Results summary

Details: [synthetic](../experiments/pose_estimation/2026-11-30_aruco_pose_synthetic/notes.md), [D435](../experiments/pose_estimation/2026-11-30_aruco_pose_d435/notes.md).

| Question | Result |
| --- | --- |
| Accuracy (synthetic, 0.05 m marker at 0.35 m ≈ 85 px, 20° view) | translation 0.66 mm, rotation 0.23° (median, `ippe_square_lm`) |
| Distance sensitivity (synthetic) | translation error ∝ z² (0.13 mm at 0.15 m → 5.8 mm at 1.0 m) |
| Viewing angle (synthetic) | best at 20–60° (≈ 0.2° median); at 0–10° rotation p95 0.7–1.15° with `ippe_square_lm` vs up to 2.0° with plain IPPE |
| IPPE vs ITERATIVE | Same accuracy once IPPE is LM-refined; ITERATIVE has no ambiguity information and fails silently on a flip |
| Occlusion | 88 % of bad poses rejected, 0 false rejections (synthetic) |
| Loss / recovery / outliers | 0 outputs while hidden, all occluded and outlier frames rejected, recovery flagged (synthetic sequence) |
| D435 640×480@60, static, `ippe_square_lm` | **59.5 Hz, 100 % of frames processed and valid, processing 2.3 ms, image age 30 ms (max 35), no accumulation**, rotation jitter 0.28°, translation jitter (0.3, 0.3, 1.2)·10⁻³ sides, reprojection 0.036 px, ≈ 0.9 CPU core |

## 10. Limitations

- The marker side is not measured. Every metric translation on the D435 is in marker sides, and the metric thresholds used there were rescaled assuming a side of about 4 cm.
- Factory intrinsics only, with zero distortion. There is no physical ground truth yet: physical results are repeatability, not accuracy.
- The physical session was static: one distance (≈ 90 px marker), nearly face-on. Distance and viewing-angle sensitivity, occlusion and loss were **not** measured physically yet.
- A small marker seen face-on at ≥ 0.5 m (≤ 60 px) has several degrees of orientation uncertainty per frame (synthetic). Keep the marker large in the image when orientation matters.
- All thresholds are preliminary.
