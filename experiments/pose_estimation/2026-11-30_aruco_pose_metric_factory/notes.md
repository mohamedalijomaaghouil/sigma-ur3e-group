# Metric ArUco pose, D435 factory intrinsics (protocol; results to follow)

> **PHYSICAL data, camera only (no robot, no controller).** Marker side 35 mm. Intrinsics: D435 factory `camera_info`. The same protocol will be repeated after our own ChArUco calibration (WP3) to compare the two calibrations.

## Setup

- The camera is fixed (table or clamp) and looks horizontally. A tape measure is taped to the table along the viewing direction, with its zero under the camera's front glass.
- The cube slides along the tape with the marker **face-on** and **centred** in the image.
- Lighting stays the same for every run.
- Distances are measured from the **front glass** to the **marker face** (`measurements.yaml`). The optical centre sits a few mm behind the glass; the fit `z_est = scale · measured + offset` absorbs that offset, so `scale` is the quantity that tests the intrinsics and the marker size.

## Runs (20 s each, everything still)

| Run | What | Command (from this folder) |
| --- | --- | --- |
| `d20`, `d30`, `d40`, `d60` | Distance sweep: jitter, distance check, rate | `bash run_position.sh d20` … |
| `t30` | Teach the desired pose at 30 cm (8 s into the run) | `TEACH_AT=8 bash run_position.sh t30` |
| `t30_back` | Cube removed and put back: offset should be ≈ 0 | `DESIRED=runs/t30/desired.yaml bash run_position.sh t30_back` |
| `t30_plus50` | Cube slid ≈ 50 mm away: offset should equal the measured shift | `DESIRED=runs/t30/desired.yaml bash run_position.sh t30_plus50` |
| `demo` | Video: cube moved slowly from 20 to 60 cm and tilted; overlay with X, Y, Z in mm, axes, orientation and rate | `VIDEO=1 bash run_position.sh demo 60` |

After each run, write the tape value into `measurements.yaml`. Then run `python3 analyse.py` to get `metrics.json`, `summary.csv` and `plots/`.

The `demo` video goes to `data/pose_estimation/2026-11-30_aruco_pose_metric_factory_video/` (not in git). Its overlay subscriber adds load, so the 60 Hz verdict comes from the `d*` runs only.

## Results

Not recorded yet.
