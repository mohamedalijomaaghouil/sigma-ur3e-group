# Pivot calibration: Monte Carlo sensitivity and conditioning (SYNTHETIC, 2026-11-26)

**Everything in this folder is synthetic.** No robot data, no PolyScope TCP, nothing about our 2FG7.

**Purpose.** Quantify how the pivot estimate degrades with the rotation range, the measurement noise, the tip play in the divot and the number of poses, and check the rank and the uncertainty estimate. This replaces the unsaved study quoted earlier in `docs/TCP_CALIBRATION.md` §3.

**Reproduce** (seeded, same numbers on every run):

```bash
cd ros2_ws/src/ur3e_calibration
PYTHONPATH=. python3 -B ../../../experiments/tcp/2026-11-26_pivot_sensitivity_synthetic/pivot_sensitivity.py
```

**Files.**
- `sweep_*.csv` — one row per setting:
  - mean, median, 95th percentile and RMS tip error;
  - predicted 1-σ;
  - median condition number and rotation spread;
  - fraction of trials with a warning.
- `rank_study.csv` — singular values of the stacked matrix for four pose designs.
- `plots/` — one figure per CSV, each titled "SYNTHETIC".

**Results.**
- The tip error is about 0.14 mm at the baseline (12 poses, tilt 30°, spin 45°).
- It grows to 0.48 mm at ±10° and to 1.6 mm at ±3°.
- The condition-number warning threshold (20) corresponds to the ±10° case.
- Rotations about a single axis give rank 5, and the solver refuses them.
- The predicted 1-σ matches the empirical error to within about 10 %. The one exception is when orientation noise dominates: at 0.2° the prediction is 0.68 mm against 0.77 mm measured, because the linear model treats the measured orientations as exact.

**Review.** These results were part of `tcp_calibration_review.zip` (26/11/2026). The independent review approved them as offline validation evidence. The CSV files here are byte-identical to that archive.

**Limitations.** The noise is Gaussian and its levels are assumptions, not measurements. The study does not model:
- pointer-offset error;
- finger compliance;
- cable drag;
- the robot's kinematic error.
