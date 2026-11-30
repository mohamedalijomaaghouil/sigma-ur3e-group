# ArUco pose estimation: synthetic ground-truth validation

> **SYNTHETIC DATA ONLY.** Pinhole camera 640×480, f = 600 px, no distortion; marker side 0.05 m (synthetic, not our cube). Images are rendered with exact ground truth and 2 grey levels of noise, then processed by the real pipeline: ArUco + edge support + PnP + default checks, with the image-age check disabled. Reproduce: `python3 run_experiment.py && python3 analyse.py` (about 40 s).

## Results

| Study | Result |
| --- | --- |
| Accuracy vs distance (20° view, `ippe_square_lm`, median) | translation 0.13 / 0.34 / 0.66 / 1.22 / 3.1 / 5.7 mm and rotation 0.09 / 0.16 / 0.23 / 0.34 / 0.44 / 0.73° at 0.15 / 0.25 / 0.35 / 0.5 / 0.75 / 1.0 m (195 → 29 px). At 1.25 m (23 px) the flip appears: rotation p95 ≈ 50° for **all** methods |
| Accuracy vs viewing angle (0.35 m) | rotation ≈ 0.2° (median) at 20–60°. At 0–10°: p95 0.7–1.15° with `ippe_square_lm` / ITERATIVE vs up to 2.0° with plain IPPE |
| IPPE vs IPPE+LM vs ITERATIVE | IPPE+LM = ITERATIVE in accuracy. Plain IPPE is slightly worse near face-on. ITERATIVE gives no ambiguity information |
| Ambiguity map (corner noise 0.2 px, 200 trials per cell) | With IPPE+LM: 0 % invalid and ≤ 4 % "accepted but > 5° off" up to 0.35 m (≥ 85 px). Near face-on at ≥ 0.5 m (≤ 60 px), 17–42 % of accepted poses are > 5° off: orientation noise, not a flip, so it is not flagged. Plain IPPE instead rejects 30–60 % of frames as ambiguous at 0.35–0.5 m face-on |
| Partial occlusion (one corner) | Bad poses (> 3 mm or > 2°) caught: reprojection 81 %, edge support 86 %, any check 88 %; **0 % of good poses rejected**. From 10 % occlusion upwards, edge support catches 100 % |
| Sequence (300 frames at 60 Hz) | Hidden: 0 outputs in 40 frames. Occluded corner: 20/20 rejected. Injected 12 px outlier corner: rejected. Normal frames: all valid, max error 1.2 mm. Recovery flagged twice |
| Filters (0.15 px corner noise) | Raw jitter 0.054 mm / 0.69°. EMA 0.3: 0.019 mm / 0.23° for 39 ms lag. Window 5: 0.020 mm for 33 ms. One-euro (1 Hz, β_t 50, β_r 5): 0.012 mm for 23 ms (best trade-off). Measured lags match theory |
| Timing (laptop) | detection + edge support 2.1 ms; PnP 0.04 ms (IPPE), slightly more with LM; estimator with all checks ≈ 0.2 ms |

## Limitations

The images are ideal: no lens distortion, no rolling shutter, no blur unless added, and a perfect planar marker. Synthetic errors are lower bounds. The "bad pose" thresholds (3 mm, 2°) and all check thresholds are preliminary.
