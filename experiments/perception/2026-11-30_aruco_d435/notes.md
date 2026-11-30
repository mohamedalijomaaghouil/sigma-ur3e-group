# ArUco detector on the RealSense D435 (ROS 2)

> **PHYSICAL data, no ground truth.** Camera only, no robot. D435 RGB at 640×480@30, factory intrinsics, auto exposure. The cube (`DICT_4X4_50`, ID 0) was on a perforated table with the camera looking down. The marker size is not measured.

## Setup

The full chain ran as the robot will use it:
- `ur3e_bringup camera.launch.py` publishes `/camera/color/image_raw` and `camera_info`;
- the `aruco_detector` node publishes `/perception/detections` and `/perception/aruco/target_corners`;
- `ros2 bag record` recorded those three topics.
`ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=77`.

The session lasted 195 s:
- the cube resting;
- then moved by hand for about 50 s, including covering it;
- then resting for about 110 s.

The marker stayed **97–118 px** wide, so the distance and tilt limits were **not** tested.

Files:
- **Reproduce:** `export_bag.py` (bag → `detections.csv`, `camera_info_factory.yaml`), then `analyse.py` (→ `metrics.json`, `static_segments.csv`, `plots/`).
- **Video:** `record_video.py` wrote `raw.mkv` (lossless, for offline re-runs) and `annotated.mp4` for the last 107 s, the static part. These stay in `data/` (`*.mp4` is ignored, and `raw.mkv` is 506 MB). `examples/d435_static_annotated.jpg` is one annotated frame; the scene shows no people.

## Results

| Metric | Value |
| --- | --- |
| Camera stream | 5843 frames, every interval 33.4 ms: **no dropped frame** |
| Frames with the target | 5718 / 5843 |
| Detection rate inside tracking spans (misses of ≤ 3 frames bridged) | **0.997**: 12 short dropouts, all while the cube was moved by hand |
| Longer losses | 3 (0.27 s, 1.13 s, 2.17 s), while the cube was moved or covered. Detection resumed at once (the timeline plot shows each loss and the recovery) |
| False markers | **0** |
| **Static repeatability, cube resting 109 s, side ≈ 101 px** | **corner jitter 0.027 px RMS** (max over corners 0.029); centre 0.024 px |
| Earlier "static" segments (8–22 s each, side 101–112 px) | 0.12–0.15 px. The scene was probably not fully still (camera or table touched); cause not verified |
| Detection processing (node log) | median 1.4–1.5 ms |
| Image stamp → corners received | median 47 ms; p95 51 ms without the video recorder, 191 ms while it encoded lossless video on the same CPU |

## Observations

- The D435 gives a much more stable detection than the laptop webcam: 0.997 vs 0.964 in the tracking spans, no false markers, regular frames.
- 0.027 px of corner noise at about 100 px is very small. Corner noise will not limit PBVS at this distance. Calibration (K, D), the marker size and the hand-eye calibration will.
- The 47 ms median age is mostly driver and transport delay, since detection takes about 1.5 ms. The controller timeout (D7, 0.1–0.2 s) must allow for it.
- Do not run heavy recording on the control computer during servoing: the video recorder raised the p95 latency from 51 to 191 ms.
- The factory `camera_info` reports **zero distortion**. Check this against our intrinsic calibration (WP3) before any pose estimation.

## Still to do

- Static repeatability at 3 distances (e.g. 20, 40, 70 cm) with a fixed exposure.
- Distance and tilt limits; corner occlusion.
- The physical marker size, then IPPE_SQUARE pose (next stage).
