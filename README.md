# Vision-based Pick-and-Place on UR3e (ROS 2 Jazzy)

> [!WARNING]
> **Target Environment — Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco:**  
> All ROS 2 packages, URDF/Xacro files, controllers, MoveIt 2 configurations, Gazebo Harmonic launch files, and Python 3.12 vision/control modules in this repository are configured and verified for **Ubuntu 24.04.5 LTS (Noble Numbat)** with **ROS 2 Jazzy Jalisco** (plus OpenCV 4.6+ compatibility). Using Humble or ROS 1 without adaptation is unsupported.

> **Project dashboard:** **[mohamedalijomaaghouil.github.io/sigma-ur3e-group](https://mohamedalijomaaghouil.github.io/sigma-ur3e-group/)** — architecture, roadmap, progress, IBVS/PBVS plans, results and documentation (built from the `Taher` branch).

SIGMA S9 semester project: a UR3e (ROS 2 Jazzy) with an Intel RealSense D435 used in **RGB-only** mode (`use_depth:=false`) and an OnRobot 2FG7 gripper detects an object, estimates its pose, and grasps it using visual servoing or collision-aware MoveIt 2 / DLS kinematics.

---

## Documentation & Task Tracking (EN / FR)

- **Group Plan (B0–B6):** [`docs/PLAN.md`](docs/PLAN.md) (English) | [`docs/PLAN_FR.md`](docs/PLAN_FR.md) (Français)
- **Task Checklist & Member Assignments (Done / TODO):** [`TASKS.md`](TASKS.md) (English) | [`TACHES_FR.md`](TACHES_FR.md) (Français)
- **Setup & Jazzy Commands:** [`docs/SETUP.md`](docs/SETUP.md) | Working rules: [`CONTRIBUTING.md`](CONTRIBUTING.md)
- **Technical & Architecture Docs (EN / FR):**
  - [`docs/PROJET_3A_VISION_UR3E_EN.md`](docs/PROJET_3A_VISION_UR3E_EN.md) | [`docs/PROJET_3A_VISION_UR3E.md`](docs/PROJET_3A_VISION_UR3E.md)
  - [`docs/DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E_EN.md`](docs/DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E_EN.md) | [`docs/DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E.md`](docs/DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E.md)
  - [`docs/PLAN_IMPLEMENTATION_GEM4_UR3E_EN.md`](docs/PLAN_IMPLEMENTATION_GEM4_UR3E_EN.md) | [`docs/PLAN_IMPLEMENTATION_GEM4_UR3E.md`](docs/PLAN_IMPLEMENTATION_GEM4_UR3E.md)
  - [`docs/RAPPORT_AVANCEMENT_ET_NOTICE_EN.md`](docs/RAPPORT_AVANCEMENT_ET_NOTICE_EN.md) | [`docs/RAPPORT_AVANCEMENT_ET_NOTICE.md`](docs/RAPPORT_AVANCEMENT_ET_NOTICE.md)

---

## Steps & Packages

| Step (`Project-3A.pdf`) | Blocks (`PLAN.md`) | Content | Where | Report |
| :---: | :---: | :--- | :--- | :--- |
| Core | `B0` | Cell bringup, 2FG7 driver, URDF/Xacro, MoveIt config, sim | `ros2_ws/src/ur3e_bringup/`, `ur_sim/`, `ur_moveit/`, `pymoveit2/` | [`reports/tp1/`](reports/tp1/TP1_UR3e_Report.pdf) |
| 1 | `B1`, `B2` | Camera intrinsics calibration, 100 Hz joint & Cartesian velocity control | `ros2_ws/src/calibration/`, `ros2_ws/src/ur3e_velocity/` | [`reports/step1/`](reports/step1/Step1_UR3e_Report.pdf) |
| 2 | `B3` | Hand-eye calibration ($AX = XB$, 5 solvers) & `J6 (+87.92°)` | `ros2_ws/src/calibration/`, `ur3e_bringup/config/ur3e_d435.calib` | [`reports/step2/`](reports/step2/Step2_UR3e_Report.pdf) |
| 3 | `B4a`, `B4b` | ArUco Auto-Detect & PnP, OpenCV vs DL, RGB-only SfM 6D pose | `ros2_ws/src/perception/`, `dl/` | [`reports/step3/`](reports/step3/Step3_UR3e_Report.pdf) |
| 4 | `B5a`, `B5b` | MoveIt 2 open-loop pick-and-place, Look-Mark-Latch, IBVS / PBVS / Hybrid 2.5D | `ros2_ws/src/servoing/`, `servoing/test/test_ur3e_vision.py` | [`reports/step4/`](reports/step4/Step4_UR3e_Report.pdf) |
| 5 | `B6` | Application scenario, Gemma 4 VLA assistant, 5-min demo integration | `ros2_ws/src/servoing/`, `ros2_ws/src/ur3e_bringup/` | [`reports/step5/`](reports/step5/Step5_UR3e_Report.pdf) |

---

## Layout

```text
ros2_ws/src/
  ur3e_bringup/    B0      cell launch (`cellule_ur3e.launch.py`), URDF/Xacro, RViz, configs, 2FG7 gripper driver
  ur3e_velocity/   B2      calibrated UR3e kinematics & Jacobian (`ur3e_kinematics.py`), ROS 2 100 Hz bridge (`ur3e_ros_bridge.py`)
  calibration/     B1+B3   camera intrinsics vs RealSense EEPROM (`calibrate_camera_intrinsics.py`), 5-solver hand-eye (`calibrate_hand_eye.py`)
  perception/      B4      ArUco/shape OpenCV pipeline (`ur3e_vision_pipeline.py`), RGB-only YOLOv8 node (`grasp_detector.py`), two-view SfM (`sfm_pose_estimator.py`)
  servoing/        B5+B6   MoveIt (`ur3e_cartesian_moveit.py`), hand & 4-corner IBVS/PBVS/2.5D (`ur3e_hand_servo.py`, `ur3e_object_servo_controller.py`), Gemma 4 Look-Mark-Latch FSM (`ur3e_gem4_assistant.py`), benchmark & 74 unit tests (`test/test_ur3e_vision.py`)
  pymoveit2/       B0+B5a  ROS 2 Jazzy MoveIt 2 Python interface
  ur_moveit/       B0+B5a  UR3e MoveIt 2 configuration
  ur_sim/          B0      Gazebo Harmonic simulation, gripper URDFs, MoveIt pick-and-place node (`pick_and_place_grasp.py`)
dl/                B4      deep learning dataset & YOLOv8 documentation (datasets, `.pt` weights, and videos live on Drive)
reports/           B0-B6   English LaTeX step reports (`step1`..`step5`), shared `template/`, and `tp1/`
docs/              B0-B6   bilingual plans (`PLAN.md`, `PLAN_FR.md`), Jazzy setup, project brief (`Project-3A.pdf`), architecture guides
data/                      ignored by git: datasets, bags, videos live on shared Google Drive
```

> [!NOTE]
> **Excluded local artifacts (as requested):** Standalone desktop GUIs (`ur3e_robot_studio.py`, `ur3e_vision_studio.py`), all local bash launchers/stoppers (`*.sh`), the upstream `Universal_Robots_ROS2_Description` source tree (installed via `ros-jazzy-ur-description`), raw datasets, `.bag`/`.mcap` recordings, `.pt`/`.pth` model weights, and `.mp4` videos are excluded from Git tracking. Use standard ROS 2 commands (`ros2 launch ur3e_bringup cellule_ur3e.launch.py`) documented in [`docs/SETUP.md`](docs/SETUP.md).

---

## Quick start

See [`docs/SETUP.md`](docs/SETUP.md) for **Ubuntu 24.04.5 LTS / ROS 2 Jazzy** build and launch instructions, and [`CONTRIBUTING.md`](CONTRIBUTING.md) for branch/PR rules.

Run the headless verification suite (after sourcing `/opt/ros/jazzy/setup.bash`):

```bash
python3 ros2_ws/src/servoing/test/test_ur3e_vision.py
```

---

## Members & Assigned Track Ownership

| Track | Member | Lead Ownership (per `docs/PLAN.md`) | Backup | Assigned Packages / Directories |
| :---: | --- | --- | --- | --- |
| **R1** | **Kamil BENMADI** *(Tech Lead)* | `B0` Infra & ROS 2 Jazzy architecture, `B2` 100 Hz velocity control, `B5b` closed-loop visual servoing (`IBVS`/`PBVS`/`2.5D`) | `B3` capture | `ur3e_bringup/`, `ur3e_velocity/`, `servoing/` (`ur3e_hand_servo.py`, `ur3e_object_servo_controller.py`, `benchmark_step4_servo.py`), `ur_sim/`, `ur_moveit/`, `pymoveit2/` |
| **R2** | **Mohamed Ali JOMAA GHOUIL** | `B1` camera intrinsics vs RealSense factory EEPROM, `B3` hand-eye calibration (`5` solvers + physical validation) | `B4b` pose | `calibration/` (`calibrate_camera_intrinsics.py`, `calibrate_hand_eye.py`), `ur3e_bringup/config/ur3e_d435.calib` |
| **R3** | **Kevin PALAIO CORREIA** | `B4` ArUco `IPPE+LM`, OpenCV contour/OBB detection & PnP, `B5a` open-loop MoveIt 2 pick-and-place | `B3` calibration | `perception/ur3e_vision_pipeline.py`, `servoing/ur3e_cartesian_moveit.py`, `ur_sim/scripts/pick_and_place_grasp.py` |
| **R4** | **Mohamed Taher GUERBEJ** *(Coordinator)* | `B4` annotated dataset & YOLOv8 detector (`dl/`), DL 6D pose comparison, dashboard & task scheduling | `B4a` OpenCV bench | `dl/`, `perception/grasp_detector.py`, GitHub dashboard |
| **R5** | **Dina MOUTIH** | `B4b` RGB-only Structure-from-Motion (SfM), `B6` application scenario & Gemma 4 FSM integration, LaTeX template & Step 1–5 report assembly | `B5a` MoveIt | `perception/sfm_pose_estimator.py`, `servoing/ur3e_gem4_assistant.py`, `reports/` (`template/`, `step1`..`step5`) |
