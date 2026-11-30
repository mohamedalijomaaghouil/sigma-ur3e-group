# Tasks & Member Assignments — UR3e Vision-Based Project (`B0`–`B6`)

**Version française :** [`TACHES_FR.md`](TACHES_FR.md)  
**Group Plan:** [`docs/PLAN.md`](docs/PLAN.md) | **Setup:** [`docs/SETUP.md`](docs/SETUP.md) | **Reference Brief:** [`docs/Project-3A.pdf`](docs/Project-3A.pdf)  
**Target Defense:** **09/02/2027 (afternoon)** — 15 min presentation + 5 min live demo

> [!WARNING]
> **Target OS & ROS 2 Environment — Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco:**  
> All software packages (`ur3e_bringup`, `ur3e_velocity`, `calibration`, `perception`, `servoing`, `pymoveit2`, `ur_moveit`, `ur_sim`), Python 3.12 code, and Gazebo Harmonic simulations in this repository run exclusively under **Ubuntu 24.04.5 LTS** and **ROS 2 Jazzy Jalisco** (with OpenCV 4.6+ compatibility).

> **Member Ownership Codes (per [`docs/PLAN.md`](docs/PLAN.md) & [`README.md`](README.md)):**  
> - **R1 — Kamil BENMADI** *(Tech Lead)*: `B0` Infra/ROS 2, `B2` 100 Hz Velocity Control, `B5b` Closed-Loop Visual Servoing *(backup `B3`)*  
> - **R2 — Mohamed Ali JOMAA GHOUIL**: `B1` Camera Calibration, `B3` Hand-Eye Calibration *(backup `B4b`)*  
> - **R3 — Kevin PALAIO CORREIA**: `B4` ArUco / OpenCV / PnP, `B5a` MoveIt 2 Open-Loop Pick-and-Place *(backup `B3`)*  
> - **R4 — Mohamed Taher GUERBEJ** *(Coordinator)*: `B4` Dataset + YOLOv8 Detector & DL Pose, Schedule & Dashboard *(backup `B4a`)*  
> - **R5 — Dina MOUTIH**: `B4b` RGB-only SfM, `B6` Application Scenario & Gemma 4 FSM, LaTeX Template & Step 1–5 Report Assembly *(backup `B5a`)*

---

## Summary by Member & Progress Status

| Member | Role | Completed Milestones | Next Assigned Priorities |
| :--- | :--- | :--- | :--- |
| **Kamil BENMADI (R1)** | Tech Lead — `B0`, `B2`, `B5b` | ROS 2 Jazzy `ros2_ws` modularization, `ur3e_kinematics.py`, 100 Hz `ur3e_ros_bridge.py`, `cellule_ur3e.launch.py`, `ur3e_gripper_2fg7.py`, `IBVS`/`PBVS`/`2.5D` (`ur3e_object_servo_controller.py`), `benchmark_step4_servo.py`, **74/74 tests OK** | Verify Gazebo/laptop builds across team, run real UR3e `IBVS` vs `PBVS` vs `Hybrid 2.5D` 100 Hz comparison, assist `B3` data capture |
| **Mohamed Ali JOMAA GHOUIL (R2)** | `B1`, `B3` | RealSense `CameraInfo` (`fx=603.84`, `fy=603.90`, `K+D`) ingestion, `calibrate_camera_intrinsics.py` (`--self-test` 0.081 px), initial `ur3e_d435.calib` + `J6 (+87.92°)` TF2, 5-solver `calibrate_hand_eye.py` | Capture 20–30 physical chessboard/ChArUco images (R2), capture 15–25 diverse Hand-Eye robot poses (R2 + R1 + R3), benchmark 5 solvers & 2FG7 corner-touch test |
| **Kevin PALAIO CORREIA (R3)** | `B4` OpenCV/ArUco, `B5a` MoveIt | Multi-dict Auto-Detect ArUco + `IPPE+LM` (`ur3e_vision_pipeline.py`), HSV/contour/OBB detector, `ur3e_cartesian_moveit.py`, `ur_sim/pick_and_place_grasp.py` | Measure live ArUco PnP accuracy on real table, benchmark OpenCV detector & pose on final object, execute safe physical MoveIt 2 Pick-and-Place trial |
| **Mohamed Taher GUERBEJ (R4)** | Coordinator — `B4` DL | RGB-only `perception/grasp_detector.py` (`use_depth:=false`, ray-table projection), `dl/README.md`, live GitHub Pages dashboard (`Taher` branch) | Curate & annotate final object dataset (Drive/`data/`), train YOLOv8 + save `.pt` on Drive, benchmark OpenCV vs YOLOv8 & add DL 6D pose |
| **Dina MOUTIH (R5)** | `B4b` SfM, `B6`, Reports | `perception/sfm_pose_estimator.py` (`405` inliers, `0.045 px`, `|\Delta Z|=0.66 mm`), Look-Mark-Latch + Gemma 4 FSM (`ur3e_gem4_assistant.py`), shared template (`reports/template/`) & Step 1–5 English drafts | Quantitatively compare SfM vs OpenCV vs DL on physical object, lead end-to-end `B6` real-cell demo, insert lab figures/videos into `reports/step1..5`, coordinate 15-min slides & 5-min rehearsal |

---

## 0. Block `B0` — Infrastructure & ROS 2 Jazzy Baseline *(Lead: R1 — Kamil BENMADI)*

- [x] **[R1 — Kamil BENMADI]** Migrate workspace to **Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco / Python 3.12** (OpenCV 4.6 ArUco shim, Gazebo Harmonic `ros_gz`, `pymoveit2`).
- [x] **[R1 — Kamil BENMADI]** Configure persistent Dual-IP Ethernet (`192.168.1.101/24`, `192.168.50.101/24`), UFW (`50001:50003/tcp`), and verify live UR3e `ur_robot_driver` + Dashboard `:29999` + RTDE.
- [x] **[R1 — Kamil BENMADI]** Implement XML-RPC (`:41414`) **OnRobot 2FG7** gripper driver (`ur3e_bringup/ur3e_gripper_2fg7.py`) with Polyscope TCP `(-2.41, +2.77, +146.95) mm`.
- [x] **[R1 — Kamil BENMADI]** Modularize packages under `ros2_ws/src/` (`ur3e_bringup`, `ur3e_velocity`, `calibration`, `perception`, `servoing`) + `cellule_ur3e.launch.py` (`mock` / `sim` / `real`).
- [x] **[R1 — Kamil BENMADI + R5 — Dina MOUTIH]** Verify headless CI/test suite (**74/74 passing** in `servoing/test/test_ur3e_vision.py`, including Xacro expansion) + shared LaTeX template (`reports/template/`).
- [ ] **[ALL — Coord: R4 Mohamed Taher GUERBEJ]** Verify clean `colcon build` and `test_ur3e_vision.py` across every member's Ubuntu 24.04.5 LTS / ROS 2 Jazzy laptop.
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Confirm remaining professor questions (lab PC ROS 2 distro, extra weekly robot slots, final list of authorized target objects).

---

## 1. Step 1 — Materials Utilization (`B1` Camera & `B2` Velocity Control)

### Block `B1` — RealSense D435 Acquisition & Camera Calibration *(Lead: R2 — Mohamed Ali JOMAA GHOUIL)*
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL + R1 — Kamil BENMADI]** Stream RGB-only RealSense D435 (`640x480 @ 30 FPS`) and parse factory EEPROM intrinsics (`K`, `D`) from `/camera/camera/color/camera_info`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL]** Implement `calibration/calibrate_camera_intrinsics.py` (`cv2.calibrateCamera` & ChArUco + factory comparison; `--self-test` RMSE `0.081 px`).
- [ ] **[R2 — Mohamed Ali JOMAA GHOUIL]** Capture 20–30 physical chessboard/ChArUco images (measured square size in mm, tilts up to 45°) on the workcell.
- [ ] **[R2 — Mohamed Ali JOMAA GHOUIL]** Benchmark calibrated `(K, D)` against factory RealSense EEPROM parameters and populate physical results/images in [`reports/step1/`](reports/step1/Step1_UR3e_Report.pdf).

### Block `B2` — Joint & Cartesian Velocity Control *(Lead: R1 — Kamil BENMADI)*
- [x] **[R1 — Kamil BENMADI]** Validate `scaled_joint_trajectory_controller` motion and safe switching to `forward_velocity_controller` (`speedj` 100 Hz) in `ur3e_velocity/ur3e_ros_bridge.py`.
- [x] **[R1 — Kamil BENMADI]** Implement calibrated `base_link` FK and geometric DLS Jacobian Cartesian velocity control in `ur3e_velocity/ur3e_kinematics.py`.
- [x] **[R5 — Dina MOUTIH + R1 + R2]** Compile TP1 ([`reports/tp1/`](reports/tp1/TP1_UR3e_Report.pdf)) and Step 1 LaTeX draft ([`reports/step1/`](reports/step1/Step1_UR3e_Report.pdf)).

---

## 2. Step 2 — System Setup: Hand-Eye Calibration (`B3`) *(Lead: R2 — Mohamed Ali, Support: R1 — Kamil, R3 — Kevin)*

- [x] **[R1 — Kamil BENMADI + R2 — Mohamed Ali JOMAA GHOUIL]** Model Eye-in-Hand RealSense D435 mount on `tool0` in `ur3e_bringup/urdf/ur3e_realsense.urdf.xacro` and auto-broadcast calibrated TF2 in `cellule_ur3e.launch.py`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL + R1 — Kamil BENMADI]** Save calibrated transform (`ur3e_bringup/config/ur3e_d435.calib`) and align `J6 (+87.92°)` frame offset + `base_link_inertia Rz(pi)` chain in `ur3e_kinematics.py`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL]** Implement 5-solver OpenCV `cv2.calibrateHandEye` benchmark (`TSAI`, `PARK`, `HORAUD`, `ANDREFF`, `DANIILIDIS`) in `calibration/calibrate_hand_eye.py` (`--self-test` OK).
- [ ] **[R2 — Mohamed Ali + R1 — Kamil + R3 — Kevin]** Collect 15–25 diverse robot poses facing a stationary ChArUco board (`tf2 base_link -> tool0` synced with `solvePnP`).
- [ ] **[R2 — Mohamed Ali + R3 — Kevin]** Quantify dispersion of ${}^{b}T_{t} = {}^{b}T_{g}\,X\,{}^{c}T_{t}$ across all 5 solvers and run physical 2FG7 tip corner-touch validation.
- [x] **[R5 — Dina MOUTIH + R2]** Compile Step 2 English LaTeX report draft ([`reports/step2/`](reports/step2/Step2_UR3e_Report.pdf)) *(insert lab RViz/touch captures after validation)*.

---

## 3. Step 3 — Perception: Detection & 6D Pose (`B4a`, `B4b`)

### ArUco Detection & Classical OpenCV (`B4a` / `B4b` — *Lead: R3 — Kevin PALAIO CORREIA*)
- [x] **[R3 — Kevin PALAIO CORREIA]** Implement multi-dictionary **Auto-Detect ArUco** + `SOLVEPNP_IPPE_SQUARE` + `solvePnPRefineLM` and contour-based jaw grasp planning (`perception/ur3e_vision_pipeline.py`).
- [x] **[R3 — Kevin PALAIO CORREIA]** Implement classical OpenCV HSV segmentation, contours, OBB angle $\theta$, and RGB-only ray-table intersection (`pixel_to_table_3d`).
- [ ] **[R3 — Kevin PALAIO CORREIA + R4 — Mohamed Taher GUERBEJ]** Run quantitative live-cell detection benchmark **OpenCV vs YOLOv8** (rate, latency, occlusion/lighting robustness).

### Deep Learning Detection & Pose (`B4a` / `B4b` — *Lead: R4 — Mohamed Taher GUERBEJ*)
- [x] **[R4 — Mohamed Taher GUERBEJ]** Implement RGB-only YOLOv8 ROS 2 inference node (`perception/grasp_detector.py`, `use_depth:=false`) and [`dl/README.md`](dl/README.md).
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Collect, annotate, and train YOLOv8 on the final target object dataset (datasets & `.pt` weights stored on Drive/`data/`).
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Implement/benchmark Deep Learning 6D pose estimation against OpenCV PnP and SfM.

### Structure-from-Motion 6D Pose (`B4b` — *Lead: R5 — Dina MOUTIH, Support: R2 — Mohamed Ali*)
- [x] **[R5 — Dina MOUTIH]** Implement RGB-only two-view SfM (`SIFT`/`ORB`, Essential Matrix, DLT, scale-constrained Bundle Adjustment) in `perception/sfm_pose_estimator.py` (`405` inliers, `0.045 px`, `|\Delta Z|=0.66 mm`, `379 ms`).
- [ ] **[R5 — Dina MOUTIH + R3 — Kevin + R4 — Mohamed Taher + R2 — Mohamed Ali]** Populate full physical comparison table **OpenCV vs DL vs SfM** in [`reports/step3/`](reports/step3/Step3_UR3e_Report.pdf).
- [x] **[R5 — Dina MOUTIH]** Compile Step 3 English LaTeX report draft ([`reports/step3/`](reports/step3/Step3_UR3e_Report.pdf)).

---

## 4. Step 4 — Control: Open-Loop & Visual Servoing (`B5a`, `B5b`)

### Block `B5a` — Open-Loop MoveIt 2 & Obstacle-Safe Pick-and-Place *(Lead: R3 — Kevin PALAIO CORREIA, Support: R5 — Dina)*
- [x] **[R3 — Kevin PALAIO CORREIA]** Implement interactive `pymoveit2` Cartesian controller (`servoing/ur3e_cartesian_moveit.py`) & `ur_sim/scripts/pick_and_place_grasp.py` with 2FG7 TCP compensation.
- [x] **[R5 — Dina MOUTIH + R1 — Kamil BENMADI]** Implement **Look-Mark-Latch** FSM, multi-seed DLS IK preserving cell posture branch ($J_3 < 0, J_5 = +90^\circ$), and 3D workcell obstacle avoidance boxes (`servoing/ur3e_gem4_assistant.py`).
- [ ] **[R3 — Kevin PALAIO CORREIA + R1 — Kamil]** Execute full end-to-end physical **Mark $\rightarrow$ Approach $\rightarrow$ 2FG7 Grasp $\rightarrow$ Move $\rightarrow$ Place** trial without E-Stop intervention.

### Block `B5b` — Closed-Loop Visual Servoing: IBVS vs PBVS vs Hybrid 2.5D *(Lead: R1 — Kamil BENMADI)*
- [x] **[R1 — Kamil BENMADI]** Implement unified 100 Hz **4-corner IBVS ($L_s \in \mathbb{R}^{8\times 6}$)**, **PBVS**, and **Hybrid 2.5D** controllers + `ServoBenchmarkLogger` in `servoing/ur3e_object_servo_controller.py`.
- [x] **[R1 — Kamil BENMADI]** Run kinematic benchmark `servoing/benchmark_step4_servo.py` and generate Step 4 simulation plots (`reports/step4/images/step4_servo_convergence.png`).
- [ ] **[R1 — Kamil BENMADI]** Run experimental comparison **IBVS vs PBVS vs Hybrid 2.5D** in Gazebo Harmonic and on the real UR3e (`forward_velocity_controller`), then add hardware plots to [`reports/step4/`](reports/step4/Step4_UR3e_Report.pdf).
- [x] **[R5 — Dina MOUTIH + R1]** Compile Step 4 English LaTeX report draft ([`reports/step4/`](reports/step4/Step4_UR3e_Report.pdf)).

---

## 5. Step 5 — Application Scenario, Integration & Defense (`B6`) *(Lead: R5 — Dina MOUTIH, Coord: R4 — Mohamed Taher GUERBEJ, All)*

- [x] **[R5 — Dina MOUTIH + R1 — Kamil]** Integrate Gemma 4 intent parser & Look-Mark-Latch pick-and-move FSM (`servoing/ur3e_gem4_assistant.py`).
- [x] **[R5 — Dina MOUTIH]** Draft and compile Step 5 English LaTeX report ([`reports/step5/`](reports/step5/Step5_UR3e_Report.pdf)).
- [ ] **[R5 — Dina MOUTIH + ALL]** Validate complete **real-world application scenario** chaining Steps 1–4 on the physical UR3e workcell.
- [ ] **[ALL — Coord: R4 Mohamed Taher GUERBEJ]** Record raw plots/bags & short `.mp4` videos on Drive for every working experiment (never push `.mp4`/`.pt`/`.bag` to Git).
- [ ] **[R5 — Dina MOUTIH + ALL]** Review & refine Step 1–5 English LaTeX reports with real lab metrics/images (`reports/step1`..`reports/step5`).
- [ ] **[ALL]** Build the **15-minute presentation** and complete timed rehearsals for the **5-minute live demo on 09/02/2027**.
