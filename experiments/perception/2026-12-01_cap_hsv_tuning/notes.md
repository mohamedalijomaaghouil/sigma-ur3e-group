# Cap detection, method A (HSV): tuning and A0/A1/A2 comparison (01/12/2026)

D435 640×480 @ 60 Hz on the UR3e flange; robot stationary; lab lighting. Current bottle: transparent light-blue, opaque dark-blue cap. Design and protocol: [docs/CAP_DETECTION.md](../../../docs/CAP_DETECTION.md).

## Steps

1. **Colour samples.** Clicks on the cap + `a` gave H 96–116, S 54–255, V 23–148 (`hsv_params_autosave` at the time). The mask took in **37 %** of the transparent bottle ring around the cap.
2. **Zone measurement** on a live top-view frame (`step1_zone_measurement/`):
   - cap: H 103–108, V ≤ 113;
   - ring: H 93–102, V ≥ 96.

   New range **H 103–112, S 70–255, V 30–125** (`hsv_params_step1_proposed.yaml`): cap covered 98.8 %, ring 0 %, solidity 0.99 (`old_vs_proposed.png`).
3. **Other views.** Tilted, hand-held, closer and farther (the user's snapshots `snapshots/*`). **Direct light on the cap** produces a specular reflection: the missing pixels are 83 % bright (V > 125) or washed-out (S < 70). Up to **24.6 %** of the cap is lost, and A0 rejects the cap in one frame (solidity 0.74).
4. **Variants A1/A2** implemented. Highlight settings compared on the snapshots:

   | A2 setting | Holes left in the cap |
   | --- | --- |
   | V ≥ 150 or S ≤ 60 | 1.9–12.6 % (still rejects 1 frame) |
   | **V ≥ 130 or S ≤ 70** | **1.3–7.1 %, all accepted** |
   | V ≥ 120 or S ≤ 80 | 1.1–3.4 % |

   - Max recovered share needed by the cap: 22 %; by a blue L distractor: 40 %. Guard set at **30 %**.
   - Profile saved: `ros2_ws/src/ur3e_perception/config/cap_profiles/dark_blue_cap.yaml`.
5. **Evaluation** with `cap_eval` on `regression_set/` (5 frames, presence labels): `results_A0_A1_A2/` (CSV per method, `summary.json`, `overlays.png`).

   | | Detected (of 5) | Single detection | Time p50 / p95 |
   | --- | --- | --- | --- |
   | A0 | 4 | 4 | 1.8 / 3.1 ms |
   | A1 | 5 | 5 | 1.4 / 2.8 ms |
   | **A2** | **5** | **5** | 1.9 / 2.8 ms |

## Files

- `run_tuner.sh`: camera + tuner.
- `hsv_params_*.yaml`: saved parameters.
- `step1_zone_measurement/`: zone statistics, comparison image, measurement script.
- `snapshots/`: the user's `p` snapshots (raw, annotated, mask, params).
- `regression_set/`: 5 raw frames + `labels.yaml`. Committed on purpose: small (2 MB) and needed to reproduce the comparison.
- `results_A0_A1_A2/`: evaluation output.

## Still open before freezing method A

- Live check of A2 (views, distances, direct light, blue distractor), with one recorded dataset per condition.
- Preliminary tests on other caps, with new profiles and no code change.
