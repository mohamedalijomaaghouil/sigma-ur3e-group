# ArUco detector on the laptop webcam (hand-held cube)

> **PHYSICAL data, no ground truth.** Laptop integrated webcam (`/dev/video0`, "Bison Integrated Camera"), not the D435. The cube was held by hand. The marker is `DICT_4X4_50` ID 0, size not measured.

## Setup

- Tool: `aruco_offline --webcam 0 --show --save-video --no-annotated --max-frames 1800 --config config/aruco.yaml --data-kind physical`, with default parameters (`subpix`).
- 1800 frames, 67 s, about 31 fps (median frame interval 32 ms; p95 68 ms, max 367 ms).
- Indoor lab, ceiling lights.
- The video and frames show people. They stay in `data/perception/2026-11-30_aruco_webcam/` (not in git) and are not used in reports or on the dashboard without everyone's consent. Only `detections.csv`, `summary.json`, the metrics and the plots are here.
- The planned protocol (static, distance, angle, rotation, occlusion, motion) was only partly followed. The marker stayed 34–61 px wide (median 57 px), so the near and far distance cases were **not tested**.

Reproduce the analysis: `python3 experiments/perception/2026-11-30_aruco_webcam/analyse.py`.

## Results

| Metric | Value |
| --- | --- |
| Frames with the target | 484 / 1800. The cube was often not shown: **this is not a detection rate** |
| Detection rate inside tracking spans (target seen, misses of ≤ 3 frames bridged) | **0.964**: 12 short dropouts (1–3 frames) in 502 frames |
| Hand-held corner jitter over 0.5 s windows | min 0.52 px, median 2.8 px. This includes hand motion, so it is an upper bound on detector noise |
| Non-target markers decoded | **1 false marker, ID 17, decoded on a face** (frame 1182). Not taken as the target |
| Processing time | median 1.18 ms, p95 1.56 ms (640×480) |

## Observations

- **False markers are possible with the small `DICT_4X4_50` dictionary.** A 4×4 code was decoded on natural texture. Our protection is the fixed target ID: it was rejected here. A false ID 0 is possible but much less likely. Options if it happens: a larger dictionary (needs a new marker), temporal consistency, size checks.
- **Short dropouts (1–3 frames) occur while the marker is visible.** Likely causes are motion blur, rolling shutter and the small marker size (≈ 57 px). This is not verified frame by frame. The controller must tolerate single missing frames (`lost_after_frames` > 1) and must never reuse old data.
- The frame interval is irregular (215 intervals > 50 ms). This comes from the webcam driver and the display and video writing in the same loop. It is not the detector, which takes about 1.2 ms.

## Still to do

- **Static repeatability:** the cube on a table, 100+ frames, at 3 distances.
- **Distance and viewing-angle limits** with a measured marker size.
- **The same tests on the D435:** next, through ROS.
