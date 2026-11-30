# ArUco pose on the D435 (640×480@60), static cube

> **PHYSICAL data, no ground truth, camera only (no robot).** The cube rests on the perforated table and the camera looks down. **The marker side is NOT measured.** The node ran with `marker_side_m = 1.0`, so every translation is in **marker sides**: multiply by the measured side to get metres. Metric thresholds were rescaled assuming a side of about 4 cm (`unit_marker_params.yaml`). Rotations, pixels, rates and timing do not depend on the side. Intrinsics: D435 factory `camera_info` (zero distortion reported).

## Runs

| Folder | What | How |
| --- | --- | --- |
| `static_60hz/` | 60 s live, method `ippe_square` (the first default), ITERATIVE logged alongside | `run_session.sh static_60hz 60 20`; teach call at 20 s (refused, see below) |
| `teach_run/`, `desired/` | 30 s live, teach after 10 s; overlay and raw video recorded (in `data/perception/2026-11-30_aruco_pose_d435_video/`, not in git) | `run_session.sh teach_run 30 10` + `record_video.py --fps 60 --annotated-topic /perception/aruco/pose_debug_image` |
| `offline_30hz/`, `offline_60hz/` | The two raw videos (107 s at 30 Hz from the morning session; 21 s at 60 Hz from `teach_run`) re-processed with the 3 methods | `ros2 run ur3e_pose_estimation pose_offline ... --methods ippe_square ippe_square_lm iterative` |
| `static_60hz_lm/` | 30 s live with the final default `ippe_square_lm` | `run_session.sh static_60hz_lm 30` |

Reproduce the tables: `python3 analyse.py` (→ `metrics.json`, `plots/`) and `python3 compare_methods.py` (→ `methods_comparison.csv`).

## Results

### Can the full pipeline sustain 60 Hz?

**Yes**, with `ippe_square_lm` (live, 30 s):
- camera 59.53 Hz, no dropped frame;
- **100 % of frames processed, 100 % valid**;
- processing (detection + edge support + PnP + checks) 2.29 ms median, 2.69 ms p95;
- image age at estimate 29.9 ms median, 35.2 ms max;
- no upward trend over 60 s (`static_60hz`: −1.7 ms/min);
- pose node ≈ 0.9 CPU core.

### PnP methods, same frames

| Recording | Method | Rotation jitter RMS / p95 | Translation std (x, y, z) [10⁻³ sides] | Reprojection RMS | Ambiguous |
| --- | --- | --- | --- | --- | --- |
| 60 Hz, nearly face-on (1.5°), marker 90 px | `ippe_square` | **2.96° / 3.96°** | 1.6, 0.9, 1.9 | 0.186 px | 99.5 % (resolved by history) |
| | `ippe_square_lm` | **0.30° / 0.52°** | 0.25, 0.2, 1.3 | 0.047 px | 0 % |
| | `iterative` | 0.30° / 0.52° | 0.25, 0.2, 1.3 | 0.047 px | — |
| 30 Hz, oblique (candidates 36° apart), marker 99 px | `ippe_square` | 0.061° / 0.105° | 0.15, 0.15, 0.9 | 0.056 px | 0 % |
| | `ippe_square_lm` / `iterative` | 0.054° / 0.092° | 0.14, 0.15, 0.85 | 0.053 px | 0 % |
| 60 Hz live, final default | `ippe_square_lm` | 0.29° / 0.49° | 0.4, 0.4, 2.1 | 0.038 px | 0 % |

What this shows:
- **Plain IPPE is not the reprojection minimum.** It left 0.19 px where 0.05 px is reachable, in 100 % of the frames.
- **Near face-on, plain IPPE jumps between two candidates 6° apart.** Choosing by history does not stop this over long runs, and temporal filters do not remove it (EMA, window and one-euro all stayed at about 2.6° RMS). After teaching, the rotation difference to the taught pose reached 6.4° (p95).
- **LM refinement** makes both candidates converge to one pose: same precision as ITERATIVE, and no false ambiguity flags. It remains able to report a genuine ambiguity, which ITERATIVE cannot (see the synthetic study). → **`ippe_square_lm` is the default.**
- **Orientation precision depends on the viewing angle:** about 0.05° oblique, about 0.3° near face-on, for a 90–100 px marker. Depth (z) is the noisiest translation component.

### Teach mode (desired pose)

- **First rule refused a still camera.** It limited the per-sample rotation spread to 0.5°; the measured spread was 0.65°, which is noise. It was replaced by a drift test (first-half vs second-half mean) plus plausibility limits.
- **Taught successfully** in `teach_run`:
  - 60 samples over 0.99 s;
  - rotation spread 0.67° RMS;
  - drift 0.0005 sides and 0.04°.
  File: `desired/desired_pose_20261130_122818.yaml`.
- **After teaching** (1138 frames), with plain IPPE: marker offset `|t − t*|` 0.002 sides median (0.005 p95). The rotation difference was 0.67° median but 6.4° p95, from the candidate switching above, and the camera offset was 0.078 sides median (0.75 p95): the lever arm of the orientation noise.

## Not done yet

- **Metric results:** they need the measured marker side.
- **Accuracy:** it needs ground truth (robot-measured motion or a calibrated target).
- **Remaining physical tests:** distance and viewing-angle sweeps, partial occlusion with a finger, target loss and recovery. These need someone to move the cube or the camera; a guided session with recording is ready (`run_session.sh` plus the recorder).
- **Calibration:** our own ChArUco intrinsics (WP3) instead of the factory ones.
