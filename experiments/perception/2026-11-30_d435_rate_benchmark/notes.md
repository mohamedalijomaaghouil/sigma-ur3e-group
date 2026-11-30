# D435 colour profiles: can the shared ArUco pipeline run at 60 Hz?

> **PHYSICAL data**: D435 plus the laptop, with the camera and the detector only (no robot). The cube was resting and the scene was static. There is no ground truth: jitter is repeatability, not accuracy. Each profile was measured once for 60 s, so the small differences are indicative only.

## Goal

Compare 640×480@30 (the baseline, experiment `2026-11-30_aruco_d435`, left unchanged), 640×480@60 and 960×540@60. Measure:
- the acquisition and detection rates;
- processing time and latency, and whether latency accumulates;
- corner jitter and detection success;
- dropped frames and CPU use;
- the correctness of `camera_info`.

## Camera and link

- **USB:** D435 serial 147122074884, firmware 5.17.0.10 (the recommended version), USB 3.2 Gen 1 link at 5000 Mb/s.
- **RGB8 profiles at 60 Hz:** 320×180, 320×240, 424×240, 640×360, 640×480, 848×480, 960×540.
- **RGB8 profiles at 30 Hz only:** 1280×720, 1920×1080.
- **Bandwidth:** 960×540 RGB at 60 Hz is 93 MB/s (≈ 750 Mb/s), well within the link.

## Method

- `run_benchmark.sh` launches `ur3e_bringup perception.launch.py color_profile:=<w,h,fps>`, which starts the camera and the detector in one launch. The debug overlay is off (production setting).
- The detector writes a per-frame timing log (`timing_log_path`) with:
  - the image age when the callback starts;
  - the conversion time;
  - the detection time;
  - the image age when the outputs are published.
- After a 5 s warm-up, `monitor.py` records for 60 s: the `camera_info` stamps (one per camera frame), the corners and detections, and the CPU of each process every 1 s.
- `monitor.py` does not subscribe to the image stream, so it does not load the pipeline it measures.
- `analyse.py` produces `metrics.json`, `summary.csv` and `plots/`.

## Results

| | 640×480@30 | 640×480@60 | 960×540@60 |
| --- | --- | --- | --- |
| Camera rate (from `camera_info` stamps) | 29.98 Hz | 59.53 Hz | 59.40 Hz |
| Dropped camera frames (intervals > 1.5 periods) | 0 | 0 | **8** (max interval 33.6 ms) |
| Camera frames processed by the detector | **100 %** | **99.97 %** | **43 %** |
| Detector output rate | 29.96 Hz | **59.51 Hz** | **25.7 Hz** |
| Detection success (processed frames) | 100 % | 100 % | 100 % |
| Detection time, median | 1.33 ms | 1.34 ms | 5.09 ms |
| Whole callback (convert + detect + publish), median / p95 | 1.8 / 2.4 ms | 2.0 / 2.6 ms | 5.7 / 7.5 ms |
| Share of the frame period used by the callback | 5 % | 12 % | 34 % |
| Image age at publish, median / p95 / max | 46.7 / 48.5 / 56 ms | **29.7 / 32.0** / 36 ms | 30.3 / 36.7 / 41 ms |
| Age, first 10 s → last 10 s | 47.2 → 46.4 ms | 26.2 → 30.6 ms | 29.8 → 31.3 ms |
| Marker side | 100.6 px | 100.6 px | 112.7 px |
| Corner jitter (RMS) | 0.036 px = 60 µrad | 0.042 px = 70 µrad | 0.062 px = 91 µrad |
| CPU, camera node / detector node (% of one core) | 2.4 / 56 % | 3.8 / **119 %** | 6.0 / 84 % |

Plots:
- `plots/latency_over_time.png`
- `plots/latency_cdf.png`
- `plots/rates_cpu_jitter.png`
- `plots/corner_scatter.png`

### Latency does not accumulate

- In all three profiles the image age stays in a fixed band over 60 s, with no upward drift.
- The fitted slope, about 1.8 ms/min at 60 Hz, comes from a single ≈ 1 ms step at t ≈ 29 s, visible in the time plot. It is not a growing queue.
- The age is bimodal, with two bands ≈ 10 ms apart. This comes from the driver and transport; the cause was not investigated.
- The design prevents a backlog: the detector subscribes with reliable QoS and depth 1, so it always takes the newest image and never works through a queue.
- At 60 Hz the image is **younger** than at 30 Hz (30 ms vs 47 ms). The delay before the callback scales with the frame period.

### Why 960×540@60 is limited to ~26 Hz: image transport, not detection

The detection callback uses only 34 % of the frame period, yet 57 % of the frames never reach it. `transport_check/` isolates the cause with a subscriber that only counts messages:

| Profile | RMW / QoS | Images received by a Python subscriber |
| --- | --- | --- |
| 640×480@60 (0.92 MB/frame) | Fast DDS, reliable | 59.6 Hz (= camera) |
| 960×540@60 (1.56 MB/frame) | Fast DDS, reliable | **38.2 Hz** |
| either | Fast DDS, best effort | 11.7–14.5 Hz |
| 960×540@60 | Cyclone DDS, default kernel buffers | 9.6 Hz |

- Moving 1.5 MB images into a Python (rclpy) node with the default middleware is the limit. With the conversion and detection added on top, about 26 Hz remains.
- Best effort is much worse, which confirms the 26/11 QoS measurement (`experiments/camera/2026-11-26_image_qos_probe`).
- Cyclone DDS would need larger kernel socket buffers (a `sudo sysctl` change). That was not done.

### `camera_info`

Checked automatically for each profile:

| | 640×480 | 960×540 |
| --- | --- | --- |
| `camera_info` size = image size | yes | yes |
| fx, fy | 603.84, 603.90 | 679.32, 679.39 |
| cx, cy (offset from the image centre) | 333.57, 248.46 (+14.1, +9.0) | 495.26, 279.51 (+15.8, +10.0) |
| HFOV × VFOV | 55.8° × 43.4° | 70.5° × 43.4° |
| D (plumb_bob) | all 0 | all 0 |
| P[:, :3] = K | yes | yes |

- **The two sets are mutually consistent:**
  - fx₉₆₀ / fx₆₄₀ = 1.1250 = 540/480;
  - the vertical FOV is identical;
  - 640×480 is the full sensor scaled to 480 rows and **cropped horizontally** (4:3 out of 16:9);
  - cx maps exactly between the two (495.26 × 480/540 − (853.3 − 640)/2 = 333.6).
- The 16:9 HFOV, 70.5°, matches the datasheet value of ≈ 69°.
- These are **factory** values. Zero distortion is not plausible for a real lens, so each profile we use must be calibrated (WP3). The intrinsics change with the profile, which is why K always comes from the paired `camera_info`.

## Conclusions

1. **640×480@60 sustains 60 Hz reliably** with the current pipeline:
   - 99.97 % of the frames are processed;
   - the image age is 30 ms median, 32 ms p95, 36 ms max;
   - no accumulation;
   - 12 % of the frame budget used.
   Cost: about 1.2 CPU cores for the detector. OpenCV's ArUco detection is multithreaded.
2. **960×540@60 does not**, with a Python node on the default middleware: about 26 Hz, and 8 camera frame drops in 60 s. Its advantages are a wider FOV (70.5° vs 55.8°) and ≈ 12 % more pixels per radian. Options if the group needs it (to be decided, none implemented):
   - a C++ detector composed with the camera driver (intra-process, no copy);
   - middleware tuning (Fast DDS data sharing or shared memory, larger socket buffers; a system change);
   - processing a region of interest only;
   - 848×480@60 (0.8 MB/frame, same 16:9 FOV), which should fit like 640×480. **Not measured.**
3. Corner jitter grows slightly at 60 Hz: 70 vs 60 µrad. A likely cause is the shorter maximum exposure (≤ 16.7 ms) and so more noise; this is not verified. At this level it is negligible compared with calibration errors.
4. The 640×480@30 re-run agrees with the baseline: 46.7 vs 47.1 ms age, 0.036 vs 0.027 px jitter (different lighting and time).

## Limitations

- One 60 s run per profile, static scene, auto exposure, one laptop. CPU and latency depend on the machine and on its load.
- The latency is measured from the driver's image stamp. The exposure time before that stamp is not included.
- The jitter is repeatability on a static scene, not accuracy.
- Dropped frames are inferred from gaps in the `camera_info` stamps. The driver's frame counter is not available through ROS.
