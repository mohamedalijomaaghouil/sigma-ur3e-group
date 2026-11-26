# Pivot calibration pipeline on synthetic data (2026-11-26)

**Purpose.** Validate the software (recorder file format → `estimate_tcp` → `metrics.json` → dashboard) on data with a **known** answer. All values are synthetic; nothing here describes our 2FG7 or its OnRobot TCP.

**Setup.** `make_synthetic.py`:
- Default TCP: 170 mm along the flange z axis (synthetic).
- True TCP = default + (0.5, −0.8, 1.5) mm, i.e. 1.8 mm away.
- Pointer: 10 mm beyond the TCP.
- Two pose sets of 12 poses on two divots: A is the fit set, B is the independent validation set.
- Tilts up to 30°, spins ±45°.
- Noise: 0.1 mm on flange positions, 0.02° on orientations, 0.05 mm divot play.

**Results** (from `metrics.json`):
- Estimated offset: (0.45, −0.90, 1.51) mm, against the true (0.5, −0.8, 1.5) mm, so about 0.1 mm error.
- Fit RMSE 0.16 mm; leave-one-out 0.19 mm; condition number 6.6.
- On the independent set B, the pivot estimate stays within 0.20 mm RMS of the divot, against 0.74 mm for the (deliberately offset) default TCP.
- Repeatability (refit on B) is 0.17 mm.

**Conclusion.** The pipeline recovers a known millimetre-level TCP offset to about 0.1 mm at this noise level. The validation-set spread separates a correct TCP from one 1.8 mm off.

**Limitations.**
- Synthetic, isotropic Gaussian noise.
- No pointer-offset error is modelled.
- The real accuracy depends on the UR3e kinematics, how well the tip stays in the divot, and the pointer measurement.
- Hardware validation is still to do (docs/TCP_CALIBRATION.md §7).

Regenerate: commands in `make_synthetic.py`.
