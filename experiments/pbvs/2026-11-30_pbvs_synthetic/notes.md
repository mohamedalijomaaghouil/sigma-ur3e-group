# Synthetic closed-loop PBVS: original vs coupled law (camera 200 mm above the marker)

> **SYNTHETIC data, no robot.**
> - Controller: the imported one with corrections C1–C7 (`docs/PBVS_CONTROLLER.md`).
> - Kinematics and hand-eye: the PRELIMINARY files. The plant uses the same model, except in `handeye_error_5deg_5mm`.
> - Parameters: `config.yaml` (gain 0.8, 12°/s, 25°/s², tolerances 2 mm / 2 mm / 1° / 1°, hysteresis 2).
> - Reproduce: `python3 -m ur3e_pbvs.scripts.pbvs_sim --out <this folder>` (about 30 s).
> - Per-run CSVs are in `data/pbvs/2026-11-30_pbvs_synthetic_runs/` (not in git).

## Simulated measurement chain

| Part | Model |
| --- | --- |
| Plant | 1 kHz; the robot follows the commanded joint velocities exactly (ideal velocity tracking) |
| Camera | 60 Hz; field-of-view check (4 corners inside 640×480, side ≥ 20 px, tilt < 75°) |
| Pose | Truth plus noise. **1x** = measured static jitter: t std (0.02, 0.02, 0.10) mm, rotation 0.4°. Delivered **32 ms** after capture (measured), stamped with the capture time. |
| Losses | `cover`: invalid status published. `silent`: nothing published, so the pose goes stale. |
| Joint states | 500 Hz, 1 ms delivery delay; dropout windows |
| Controller | 100 Hz, same `MeasurementBuffer` and controller as the live node |

Start: `q = [−90, −112, −68, −90, 90, 0]°` (camera looking down), with the marker placed so that the camera sees the initial error given in each scenario.

## Results (both laws, identical initial conditions, noise 1x, latency 32 ms)

| Scenario | Law | ALIGNED at [s] | Settled (3 mm, 1.5°) [s] | Final error [mm / deg] | Max lateral [mm] | Min corner margin [px] | RMS jerk [deg/s³] |
| --- | --- | --- | --- | --- | --- | --- | --- |
| translation (+40, −30, +80 mm) | original | 5.37 | 4.99 | 2.3 / 0.07 | 50.0 | 146 | 1291 |
|  | coupled | 5.27 | 5.06 | 2.5 / 0.07 | 50.0 | 146 | 1539 |
| tilt_x_centred (12°, centred, 200 mm) | original | 6.00 | 5.28 | 2.0 / 0.13 | **15.9** | 130 | 1482 |
|  | coupled | **2.97** | **2.76** | 1.1 / 1.27 | **3.2** | 176 | 1188 |
| tilt_y_centred (−12°) | original | 6.39 | 5.78 | 2.0 / 0.12 | **17.7** | 175 | 1476 |
|  | coupled | **3.47** | **3.25** | 2.6 / 0.96 | **4.3** | 175 | 1180 |
| yaw_centred (30°) | original | 4.54 | 4.41 | 1.3 / 1.33 | 2.1 | 158 | 1196 |
|  | coupled | 4.54 | 4.41 | 0.9 / 1.33 | 2.1 | 158 | 1406 |
| combined (+50, −40, +100 mm; tilt 12°, yaw 25°) | original | 5.95 | 5.45 | 2.1 / 0.31 | 64.0 | 121 | 1442 |
|  | coupled | 5.24 | 4.92 | 2.3 / 0.55 | 64.0 | 121 | 1570 |
| combined_large (+70, +50, +120 mm; tilt 20°, yaw 60°; 15 s) | original | 10.09 | 9.36 | 1.9 / 0.19 | 86.0 | 93 | 1228 |
|  | coupled | 8.40 | 8.07 | 2.3 / 0.99 | 86.7 | 93 | 1271 |
| loss_cover (marker covered 1.0–1.6 s) | original | 6.55 | 6.05 | 2.2 / 0.30 | 64.0 | 121 | 1426 |
|  | coupled | 5.79 | 5.49 | 2.3 / 0.54 | 64.0 | 121 | 1551 |
| loss_silent_stale (no perception 1.0–1.4 s) | original | 6.34 | 5.83 | 2.1 / 0.27 | 64.0 | 121 | 1430 |
|  | coupled | 5.52 | 5.23 | 2.3 / 0.51 | 64.0 | 121 | 1549 |
| joint_dropout (no joint states 1.0–1.2 s) | original | 6.17 | 5.57 | 2.1 / 0.27 | 64.0 | 121 | 1464 |
|  | coupled | 5.24 | 4.98 | 2.4 / 0.57 | 64.0 | 121 | 1552 |
| handeye_error_5deg_5mm (true hand-eye ≠ controller's) | original | 6.64 | 5.89 | 1.9 / 0.17 | 64.0 | 121 | 1541 |
|  | coupled | 5.19 | 4.77 | 2.1 / 0.55 | 64.0 | 121 | 1566 |

How to read the columns:
- **Errors** are TRUE pose errors.
- **"Max lateral"** includes the initial offset.
- **"Min corner margin"** is the closest any marker corner came to the image border; the marker never left the image.
- **RMS jerk** is dominated by noise and by the acceleration ramp switching on and off (bang-bang). Use it only to compare runs.

Plots in `plots/`, one per scenario, showing both laws: true translation and orientation errors, camera twist, joint velocities, and the marker centre's path in the image. The latency/noise sweep is in `plots/robustness_latency_noise.png`.

### Centred but mis-oriented (the ALIGNED check)

- In `tilt_*_centred` and `yaw_centred` the marker starts centred at exactly 200 mm with the wrong orientation.
- Both laws keep reporting TRACKING while the orientation is wrong.
- Over **all runs**, the largest TRUE errors at any step reported ALIGNED were:
  - 2.0 mm lateral and 2.6 mm depth;
  - 1.28° tilt and 1.35° yaw.
- The tolerances are 2 mm / 2 mm / 1° / 1°. The small excess is the 0.4° measurement noise: the controller decides on measured, not true, errors.
- Without C1 this case was reported ALIGNED at the first step (unit test `test_original_criterion_missed_tilt`).

### Target loss and stale data (controlled stops, original law; coupled identical)

| Event | Stop begins | Then |
| --- | --- | --- |
| Covered at 1.0 s | 1.04 s: the invalid status arrives after 32 ms latency, then the next control tick | Ramp from 12°/s to 0 at 25°/s², zero at 1.51 s (0.47 s). Tracking again at 1.64 s. |
| Perception silent at 1.0 s | 1.09 s (pose older than 0.10 s) | Ramp; perception came back at 1.4 s, tracking at 1.44 s |
| Joint states stop at 1.0 s | 1.05 s (joint state older than 0.05 s) | Ramp; tracking again at 1.21 s |

In every case the maximum joint deceleration was 25°/s², so there was no velocity jump.

### Robustness (combined scenario; latency 0 / 32 / 66 / 83 ms × noise 0 / 1 / 3x)

| Law | ALIGNED at [s] | Settled [s] | Final error [mm] | Final rotation error [deg] |
| --- | --- | --- | --- | --- |
| original | 5.70–6.00 | 5.36–5.50 | 1.99–2.25 | 0.23–0.33 |
| coupled | 4.87–5.30 | 4.76–5.01 | 1.49–2.43 | 0.34–0.57 |

- Latency up to 83 ms has little effect at λ = 0.8, whose time constant is 1.25 s.
- Noise raises the jerk but not the final error.
- At **3x noise and 32 ms**, both laws ended TRACKING rather than ALIGNED: the noise still crosses twice the tolerance occasionally.
- Latency above about 83 ms would exceed the freshness limit (0.10 s) and cause stops; that is the intended behaviour.

## Conclusions

1. **Both laws reach the 200 mm pose** in every scenario. Final true errors are at most 2.6 mm and 1.33°, inside the ALIGNED box.
2. **The coupled law helps when the camera must rotate:**
   - pure tilt settles about 2x faster (2.8–3.3 s vs 5.3–5.8 s), with 4x less sideways marker drift (3–4 mm vs 16–18 mm);
   - combined errors are 0.5–1.3 s faster;
   - pure yaw and pure translation are identical, because the coupling term is zero there.
3. **The original law stays the baseline,** as decided. It converges everywhere, ends with slightly smaller rotation errors (it stops later inside the box), and never lost the marker here (margin ≥ 93 px).
4. **A 5° / 5 mm hand-eye error** still converges; the closed loop absorbs it. A larger error, close to the 88° mounting rotation, would not.
5. **Loss, stale data and joint dropout** all give controlled stops, with timing consistent with the configured limits.

## Limits of this study

- **The robot is modelled as ideal:** no velocity-tracking lag, and no `speed_scaling` or RTDE delay.
- **The model is perfect** (except the hand-eye scenario), and the noise is white Gaussian.
- **The robot pose was the same in every run,** so singularities and joint limits weren't tested.
- **Nothing here validates the preliminary calibration files.**
