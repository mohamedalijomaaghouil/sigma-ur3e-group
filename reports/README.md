# Reports

Each step report is authored in **English** using the shared SIGMA Clermont template in `template/` (`ur3e_step_style.sty` + `logo_sigma.png`).

- `tp1/` — Initial ROS 2 Jazzy MoveIt 2 & Gazebo Harmonic TP1 report
- `step1/` — Step 1: Materials Utilization (`CameraInfo`, intrinsic calibration, 100 Hz joint & Cartesian velocity)
- `step2/` — Step 2: System Setup (`AX = XB` Hand-Eye calibration across 5 OpenCV solvers)
- `step3/` — Step 3: Perception (ArUco Auto-Detect + `IPPE+LM`, OpenCV vs YOLOv8, RGB-only two-view SfM)
- `step4/` — Step 4: Control (Look-Mark-Latch & obstacle-aware IK, 4-corner IBVS vs PBVS vs Hybrid 2.5D benchmark)
- `step5/` — Step 5: Application Scenario (Gemma 4 VLA & safe cell integration)

Build a step report cleanly under **Ubuntu 24.04.5 LTS** with:
```bash
cd reports/step4 && latexmk -pdf -interaction=nonstopmode Step4_UR3e_Report.tex
```
