# Shared perception (detection and 2D features)

**Status (30/11/2026).**
- Phase 1 (ArUco) is implemented in `ros2_ws/src/ur3e_perception`.
- It is validated **offline on synthetic images** (§6).
- First **physical** tests (§7): the laptop webcam, and the D435 through ROS 2, both on the cube. No robot was involved.
- Classical cap detection: method A (HSV colour, variants A0/A1/A2) implemented, see [CAP_DETECTION.md](CAP_DETECTION.md). Methods B/C and deep learning: not started.

Related: [architecture.md](architecture.md) (D5), [conventions.md](conventions.md) (pixels, frames), [IBVS.md](IBVS.md), [PBVS.md](PBVS.md).

## 1. Three different tasks

| Task | Question | Output | Owner |
| --- | --- | --- | --- |
| Object detection | Where is the target in the image? | Box, mask or marker | **Common** (`ur3e_perception`) |
| 2D feature extraction | Which image measurements describe it? | Corners, centre, contour, area (pixels) | **Common** primitives (`ur3e_perception`). Each controller builds its own feature vector from them: IBVS defines `s`, PBVS gives them to pose estimation |
| Pose estimation | Where is it in 3D, relative to the camera? | `T_cam_target` | **PBVS group** (`ur3e_pose_estimation`). IBVS may use it for depth `Z` only as a comparison |

The detection part does **not** need camera calibration. Everything metric (undistortion, PnP, depth) belongs to pose estimation, which takes K and D from the paired `camera_info`.

## 2. Architecture

```mermaid
flowchart LR
  CAM["/camera/color/image_raw"] --> DET
  subgraph P["ur3e_perception (common)"]
    DET["Detector<br/>aruco | classical | dl"] --> F["DetectionFrame<br/>(all detections, stamp, frame_id, latency)"]
    F --> MON["TargetMonitor<br/>(select target, explicit loss)"]
  end
  F --> T1["/perception/detections<br/>Detection2DArray"]
  MON --> T2["/perception/aruco/target_corners<br/>PolygonStamped (empty = no target)"]
  T2 --> IBVS["IBVS (Group A)<br/>features s"]
  T2 --> PE["ur3e_pose_estimation (Group B)<br/>+ camera_info, marker size"]
  PE --> PBVS["PBVS"]
```

Code rules (from CLAUDE.md):
- The algorithms are in `core/` (pure Python + OpenCV, no ROS). The ROS wrapper is in `nodes/`.
- Overlays are in `core/visualization.py`, separate from the algorithms.
- Other groups may import `ur3e_perception.core`, and only that.

## 3. Common detection interface

`ur3e_perception/core/detection.py`. Every method returns a `DetectionFrame` for each image:

| Field | Meaning |
| --- | --- |
| `stamp` | Acquisition time of the image [s] (ROS `header.stamp`); `None` for still images |
| `frame_id` | Optical frame of the image |
| `image_size` | (width, height) [px] |
| `method` | `aruco`, later `classical`, `dl` |
| `detections` | **All** objects found (several markers allowed) |
| `processing_time_s` | Time spent in the detection algorithm only |

Each `Detection` fills only what its method measures. The other fields stay `None`, and a consumer checks what it needs with `detection.require('keypoints')`.

| Field | ArUco | Classical (planned) | DL (planned) |
| --- | --- | --- | --- |
| `bbox` (u_min, v_min, u_max, v_max) | yes | yes | yes |
| `center` (2,) | diagonal intersection (§5.3) | ellipse centre | from mask / keypoints |
| `keypoints` (K, 2) + `keypoint_names` | 4 ordered corners | — | YOLO-pose keypoints |
| `contour` (M, 2) | marker outline | cap contour | mask outline |
| `mask` (H, W) | — | segmentation | YOLO-seg mask |
| `area_px` | polygon area | contour area | mask area |
| `score` | — (decoding has no confidence) | — | network confidence |
| `instance_id` | marker ID | — | — |

All coordinates are **raw (distorted) pixels**, OpenCV convention: u to the right, v down, origin at the centre of the top-left pixel.

**Target selection and loss** (`select_target`, `TargetMonitor`):
- A frame gives `DETECTED` only when exactly one instance of the target exists in **that** image.
- Two markers with the target ID give `AMBIGUOUS`, and no detection is returned. The code never picks one silently.
- A frame without the target returns `detection = None` immediately. A previous detection is **never** reused or predicted.
- `lost` becomes true after `lost_after_frames` consecutive misses. `recovered` marks the first detection after a loss.
- Frames must come in acquisition order (a stamp that goes backwards raises an error; the node then resets the monitor).
- A controller must not command motion when `detection` is `None`, and it must check the image stamp against its own timeout (D7).

**ROS 2 mapping** (node `aruco_detector`):

| Topic | Type | Content |
| --- | --- | --- |
| `/perception/detections` | `vision_msgs/Detection2DArray` | All decoded markers (D5): `id` = marker ID, `class_id` = `aruco_marker`, score 1.0, axis-aligned box. An empty array means nothing was decoded |
| `/perception/aruco/target_corners` | `geometry_msgs/PolygonStamped` | **Proposed addition to the D5 topic table.** The 4 ordered corners of the target, in raw pixels. The polygon is **empty** when the target is missing or ambiguous. `Detection2DArray` cannot carry corners, and this standard message avoids a custom one (deferred by scope) |
| `/perception/aruco/debug_image` | `sensor_msgs/Image` | Overlay, computed only when someone subscribes |

Every output copies the input image header (stamp, `frame_id`). The centre is not published separately: consumers compute it with `geometry2d.diagonal_intersection` on the corners. Image QoS is reliable with depth 1, so stale images are never queued (same default as `ur3e_camera`; the group decision on QoS is still pending).

## 4. ArUco: principle

An ArUco marker is a square with a black border and an n×n grid of black and white cells. The grid encodes an ID from a predefined **dictionary**. Our cube uses `DICT_4X4_50`: 4×4 data bits, 50 IDs, and the marker on the cube is ID 0. The dictionaries are generated so that any two codewords, in all four rotations, are separated by a minimum Hamming distance. This allows:
- some bit errors to be corrected;
- the marker orientation to be recovered, so corner 0 is always the same physical corner.

OpenCV detection pipeline (Garrido-Jurado et al. 2014; parameters in `cv2.aruco.DetectorParameters`):

1. **Adaptive thresholding** of the grey image, at several window sizes. Threshold = local mean minus a constant `C` (default 7 grey levels).
2. **Contours → quadrilaterals:** polygon approximation, keeping convex 4-gons. Too small or too large perimeters are rejected (`minMarkerPerimeterRate` = 0.03 of the largest image side by default).
3. **Perspective removal:** the homography from the 4 corners to a canonical square. The cells are sampled and binarised with Otsu.
4. **Decoding:** the border cells must be black. The inner bits are matched against the dictionary in the 4 rotations, with limited error correction. The corner order is rotated so that corner 0 is the marker's top-left.
5. **Corner refinement** (`cornerRefinementMethod`): `NONE`, `SUBPIX` (our primary), `CONTOUR` or `APRILTAG`.

## 5. Mathematics

### 5.1 Sub-pixel corner refinement (`SUBPIX` = `cv2.cornerSubPix`)

Let q be the true corner and p_i the pixels of a window around it.
- If p_i lies on an edge, its image gradient ∇I(p_i) is orthogonal to the edge, which passes through q.
- If p_i lies in a uniform region, ∇I(p_i) = 0.

In both cases ∇I(p_i)ᵀ (q − p_i) = 0. Minimising the sum of squares over the window gives a linear system:

  (Σᵢ wᵢ ∇Iᵢ ∇Iᵢᵀ) q = Σᵢ wᵢ ∇Iᵢ ∇Iᵢᵀ pᵢ

with Gaussian weights wᵢ. It is solved iteratively, re-centring the window, until q moves less than `refinement_min_accuracy` (0.01 px) or after `refinement_max_iterations` (30) iterations. Window: `refinement_win_size` = 5, i.e. 11×11 px.

The model is exact for an ideal corner. Blur and the finite window, however, bias it at the "L" corner of a solid square (unlike the "X" corner of a chessboard). §6 measures this bias.

### 5.2 Corner order

OpenCV returns the corners clockwise as seen on screen, starting from the marker's top-left. In the marker frame (z out of the marker):

  c₀ = (−L/2, +L/2), c₁ = (+L/2, +L/2), c₂ = (+L/2, −L/2), c₃ = (−L/2, −L/2)

These are the object points of `cv2.SOLVEPNP_IPPE_SQUARE`. The order follows the **marker**, not the image, and the tests check it for in-plane rotations of 0–360°. With v pointing down, the shoelace area of the detected polygon is positive (§5.4).

### 5.3 Projected centre: intersection of the diagonals

In homogeneous coordinates, the line through two points a and b is l = a × b, and two lines meet at x = l₁ × l₂:

  l₁ = c̃₀ × c̃₂, l₂ = c̃₁ × c̃₃, x = l₁ × l₂, center = (x₁/x₃, x₂/x₃)

Why this point:
- A pinhole projection maps lines to lines and keeps incidence. The diagonals of the square meet at its centre, so their images meet at the **image of the centre**.
- The mean of the 4 image corners is not the image of the centre under perspective. In a unit test with a 0.9 rad tilt, the two differ by more than 0.05 px, while the diagonal intersection matches to 10⁻⁹ px.
- With lens distortion, the property only holds after undistortion. The detector works on raw pixels, so pose estimation must undistort the corners (`cv2.undistortPoints`) and recompute the centre if it needs it exactly.
- A corner bias that moves every corner along its own diagonal (inwards or outwards) leaves both diagonals, and so their intersection, unchanged. That is why the centre error in §6 can be much smaller than the corner error.

### 5.4 Area and contour

Shoelace formula, A = ½ Σᵢ (uᵢ vᵢ₊₁ − uᵢ₊₁ vᵢ), in px². The sign is positive for clockwise-on-screen order; `area_px` stores |A|. The area is a raw image feature (for example, an IBVS depth-related feature). It is not a metric area.

### 5.5 Latency and timestamps

- `processing_time_s` measures only the detector, including the BGR→grey conversion.
- The node also logs the image age at output, now − `header.stamp`. This adds transport and queueing time.
- The acquisition time is always the image stamp, never the processing time. Webcam frames are stamped with the host clock right after `grab()`, which approximates the exposure time.

## 6. Synthetic validation (offline, SYNTHETIC DATA ONLY)

Experiment: [`experiments/perception/2026-11-30_aruco_synthetic/`](../experiments/perception/2026-11-30_aruco_synthetic/notes.md). Results are reported there and summarised here.

**Image generation** (`core/synthetic.py`):
- An exact pinhole camera without distortion: 640×480, f = 600 px. These are synthetic values, not the D435.
- The marker texture is warped with the homography H = K [r₁ r₂ t], at 4× supersampling, then box-filtered to the output size. This approximates pixel area integration.
- The ground-truth corners are the analytic projections of the marker corners, in the pixel-centre convention. A unit test checks the renderer itself: the edge falls exactly between two pixels.

**Degradations:** distance (apparent size), viewing angle, in-plane rotation, exposure gain (including clipping), contrast, shading gradient, motion blur, sensor noise, occlusion (a corner or a band across the marker), multiple markers, a marker from another dictionary, two copies of the target, a loss/recovery sequence, and latency at 3 resolutions. 30 random trials per level (fixed seed), 2 grey levels of noise in every image.

### 6.1 Main results (synthetic; details and tables in the experiment notes)

| Question | Result (`subpix`) |
| --- | --- |
| Corner accuracy, marker side 30–250 px, tilt ≤ 65° | median RMSE **0.18–0.24 px**; centre error ≈ 0.05 px |
| Smallest marker detected reliably | ≈ 15 px side (rate 1.0); 12 px: 0.90; 10 px: 0.50 |
| Refinement alternatives | `none`, `contour` ≈ 0.6–0.75 px. `apriltag` precise but **shifted by ≈ +0.43 px in u and v** (unconfirmed half-pixel convention issue) and 14× slower |
| Illumination | Works down to ≈ 12–15 grey levels of marker contrast; fails below. Clipping (over-exposure) triples the corner error |
| Motion blur | Detected up to 16 px of blur, but corner error ≈ 0.8 px at 8 px blur and 4.5 px at 16 px |
| Partial occlusion | A corner occluded by 5–20 % of the side: still decoded, **wrong corner (1.6–6.4 px)**. A band across the border: never detected |
| Multiple markers / other dictionary / duplicates | No false ID; duplicate target IDs always reported ambiguous |
| Loss / recovery | 103/103 visible frames detected; **0/47 outputs while hidden** (no stale data) |
| Latency (laptop) | 1.8 ms at 640×480, 5.0 ms at 1280×720, 11.9 ms at 1920×1080 (median) |

Consequences for the next stages:
- Pose estimation must undistort the corners and check the reprojection error, because an occluded corner is not flagged.
- The camera exposure should be fixed, without clipping on the white marker border.
- Robot speed during servoing should keep the motion blur well under 8 px.

## 7. Physical tests

The marker size is not needed for these detection tests.

### 7.1 Done on 30/11/2026 (short sessions, no ground truth)

| Camera | Experiment | Main results |
| --- | --- | --- |
| Laptop webcam, hand-held cube, 67 s | [`2026-11-30_aruco_webcam`](../experiments/perception/2026-11-30_aruco_webcam/notes.md) | 0.964 detection while tracking (short 1–3-frame dropouts); **1 false marker (ID 17) decoded on a face**, correctly not taken as the target; 1.2 ms per frame |
| D435 640×480@30, ROS 2 chain, cube on the table, 195 s | [`2026-11-30_aruco_d435`](../experiments/perception/2026-11-30_aruco_d435/notes.md) | No dropped frame; 0.997 detection while tracking; no false marker; **static corner jitter 0.027 px RMS** at ≈ 100 px side; image age at output 47 ms median |

| D435 profiles 640×480@30 / 640×480@60 / 960×540@60, ROS 2 chain, static cube, 60 s each | [`2026-11-30_d435_rate_benchmark`](../experiments/perception/2026-11-30_d435_rate_benchmark/notes.md) | **640×480@60 sustains 60 Hz**: 99.97 % of frames processed, image age 30 ms median / 36 ms max, no accumulation, 12 % of the frame budget, ≈ 1.2 CPU cores. **960×540@60 does not** (≈ 26 Hz): the limit is moving 1.5 MB images into a Python node with the default DDS (a counting-only subscriber gets 38 Hz), not detection (5.7 ms) |

Camera profile:
- The profile is a launch argument, never hard-coded: `ros2 launch ur3e_bringup perception.launch.py color_profile:=<w>,<h>,<fps>`.
- The intrinsics differ per profile. 640×480 is a horizontally cropped 4:3 view (HFOV 55.8°); 960×540 is the full 16:9 view (70.5°). So every profile used needs its own calibration, and K is always read from the paired `camera_info`.
- The factory `camera_info` reports zero distortion for every profile. To be checked against WP3.

Not covered yet: distance and tilt limits, corner occlusion, static repeatability at several distances, fixed exposure.

### 7.2 Protocol for the remaining tests

| Test | Source | Command | What to record |
| --- | --- | --- | --- |
| Cube photo(s) | Phone / laptop photos of the cube, saved in `data/` (not in git) | `aruco_offline --images <folder> --out experiments/perception/<date>_aruco_cube_photos --data-kind physical` | ID 0 found, overlay |
| Webcam | `/dev/video0` | `aruco_offline --webcam 0 --show --save-video --max-frames 600 --out ...` | Detection rate at several distances and angles, latency, loss/recovery when the cube is hidden |
| RealSense D435 | `/camera/color/image_raw` (`ur3e_bringup camera.launch.py`) | `ros2 run ur3e_perception aruco_detector --ros-args --params-file .../aruco.yaml` | Same, plus image age; record a rosbag for replay |
| Static repeatability | D435 or webcam on a tripod | `aruco_offline` on 100 frames of a static cube | Corner standard deviation (px). This needs no ground truth and is comparable with the synthetic noise results |

## 8. Limitations

- Every quantitative result so far is synthetic. The renderer has no lens distortion, no rolling shutter (the D435 RGB sensor is rolling-shutter), no defocus, no JPEG compression and no real sensor noise.
- ArUco does not flag a corner that is partly occluded. The marker is still decoded but that corner is wrong (§6). Pose estimation must check the reprojection error.
- Nothing in the image distinguishes two physical markers with the same ID. They are reported as ambiguous and the target is refused.
- Detection works in raw pixels. Any metric use must undistort first.
- The marker size is still to be measured, and it is needed only for pose estimation.
- `score` is not defined for ArUco. The ROS message uses 1.0 to mean "decoded".

## 9. Next stages

**Update 30/11/2026:** items 1–8 below, as far as perception is concerned, are implemented in `ur3e_pose_estimation`; see [POSE_ESTIMATION.md](POSE_ESTIMATION.md). The PBVS law itself is not part of perception.

Original list:

These follow the PBVS group's plan and start only after the physical ArUco tests:
1. camera calibration integration;
2. `solvePnP` with `IPPE_SQUARE` (and the planar ambiguity, i.e. both IPPE solutions, with reprojection error);
3. pose stability and temporal filtering;
4. desired camera-to-target pose;
5. translation and θu errors;
6. the PBVS law;
7. the twist transformation to the control frame;
8. synthetic closed loop;
9. simulation;
10. the custom controller and MoveIt Servo;
11. the physical robot.

For the classical and DL cap detectors, the `Detection` fields to fill are listed in §3.

## 10. References

- S. Garrido-Jurado, R. Muñoz-Salinas, F. J. Madrid-Cuevas, M. J. Marín-Jiménez. *Automatic generation and detection of highly reliable fiducial markers under occlusion*. Pattern Recognition 47(6), 2014.
- F. J. Romero-Ramirez, R. Muñoz-Salinas, R. Medina-Carnicer. *Speeded up detection of squared fiducial markers*. Image and Vision Computing 76, 2018.
- W. Förstner, E. Gülch. *A fast operator for detection and precise location of distinct points, corners and centres of circular features*, 1987 (the principle behind `cornerSubPix`).
- R. Hartley, A. Zisserman. *Multiple View Geometry in Computer Vision*, 2nd ed., 2004 (homogeneous lines and points, projective invariance).
- T. Collins, A. Bartoli. *Infinitesimal plane-based pose estimation*, IJCV 109, 2014 (IPPE, for the next stage).
- OpenCV 4.8 documentation, `aruco` module (`ArucoDetector`, `DetectorParameters`).
