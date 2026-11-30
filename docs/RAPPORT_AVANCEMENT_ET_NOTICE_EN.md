# 3A Project — Vision-Based Robotic Application (UR3e)

> [!WARNING]
> **Environment:** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — standalone Studio GUIs and `.sh` scripts are excluded from this GitHub repository.

# Audit of `PLAN.md`, Real Progress Report & Operations Manual

**Version française :** [`RAPPORT_AVANCEMENT_ET_NOTICE.md`](RAPPORT_AVANCEMENT_ET_NOTICE.md)  
**Team Members:** Kamil BENMADI, Kevin PALAIO CORREIA, Mohamed Taher GUERBEJ, Mohamed Ali JOMAA GHOUIL, Dina MOUTIH  
**Course:** Application of Intelligent Robotics (AIR 3A) — Supervisor: Dr. Mohammad ALKHATIB  
**Platform:** Universal Robots UR3e (e-Series) under **ROS 2 Jazzy Jalisco** (Ubuntu 24.04 LTS)  
**Vision:** Intel RealSense D435 configured in **Eye-in-Hand** mode (mounted on `tool0`)  
**Audited Source File (kept intact):** [`PLAN.md`](PLAN.md)  
**Defense and live demo date:** **09/02/2027 (afternoon)** *(updated `Project-3A.pdf` of 06/10/2026, sent by Dr. Alkhatib on 10/11; see `docs/PLAN.md`)*

---

## 1. Critical Audit of `PLAN.md`

### 1.1. What Was Checked Inside `PLAN.md`
In the initial planning file:
- **Only one item was checked (`[x]`)** in the starter checklist:
  - `[x] Repo created and pushed`
- **All remaining items were unchecked (`[ ]`)**:
  - `[ ] Answer the open questions with the professors`
  - `[ ] ROS2 workspace builds on every laptop`
  - `[ ] Robot moving in Gazebo with MoveIt (TP1 ported to ROS2)`
  - `[ ] Camera calibration images taken, first K computed`
  - `[ ] ArUco detected live with a pose printed`
- **Role assignments (R1 to R5):** Member names were left blank.

---

### 1.2. Answers to the 5 Open Questions from `PLAN.md`

| Question from `PLAN.md` | Factual Answer & Evidence in Repo | Status |
| :--- | :--- | :---: |
| **1. Defense date** | **09/02/2027 (afternoon)**, confirmed by the updated `Project-3A.pdf` (06/10/2026). | **Resolved** |
| **2. ROS 2 distribution on lab PCs** | **ROS 2 Jazzy Jalisco** on Ubuntu 24.04 LTS (migrated from Humble / 22.04), verified via `ros2 launch ur3e_bringup cellule_ur3e.launch.py` and `/opt/ros/jazzy`. | **Validated** |
| **3. Camera mounting (Eye-in-hand vs Eye-to-hand)** | **Eye-in-Hand** (RealSense D435 bolted onto `tool0`), documented in [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib) and [`ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro`](../ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro). | **Validated** |
| **4. Lab slots on the real robot** | Weekly AIR lab schedule; complemented by Gazebo Harmonic simulation (`ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=sim`). | **Operational** |
| **5. Target object(s) and gripper** | Physical workcell runs the **OnRobot 2FG7** gripper (`192.168.1.102:41414`, Polyscope TCP `(-2.41, +2.77, +146.95) mm`, `ur3e_gripper_2fg7.py`); simulation URDFs also include Robotiq 2F-85. Final demo object to confirm with supervisor. | **2FG7 Live / Object TBD** |

---

## 2. Actual Progress Summary: Done vs Remaining

```text
Work Blocks (PLAN.md)                 Actual Qualification
────────────────────────────────────────────────────────────────────────────────
[B0] Infrastructure           ────►   DONE & VERIFIED (Dual-IP, ROS 2 Jazzy, 74/74 tests)
[B1] Camera calibration       ────►   TOOLED: Live EEPROM K+D + calibrate_camera_intrinsics.py (physical shots pending)
[B2] Velocity control         ────►   DONE: 100 Hz speedj, calibrated Jacobian & ROS bridge ready
[B3] Hand-eye calibration     ────►   DONE & TOOLED: T_tool0_cam auto-published TF2 + calibrate_hand_eye.py (5 solvers)
[B4a] Object detection        ────►   DONE (OpenCV) / READY (YOLOv8 RGB-only node; final weights TBD)
[B4b] Pose estimation         ────►   ARUCO IPPE+LM & RAY-PLANE DONE / OFFLINE SfM CODED (sfm_pose_estimator.py)
[B5a] Open-loop grasp         ────►   DONE (CODE): MoveIt 2 + collision-aware IK DLS + Look-Mark-Latch (real trial pending)
[B5b] Visual servoing         ────►   DONE (CODE & SIM): 4-corner IBVS / PBVS / Hybrid 2.5D + benchmark (real trial pending)
[B6] Scenario & Demo          ────►   INTEGRATED (Studio + Gemma 4) & 5 English LaTeX reports compiled; live demo pending
```

### Completed Engineering Foundation
1. **Block B0 — Infrastructure, Modularity & Launchers:**
   - Dual-IP Ethernet profile (`192.168.1.101/24` and `192.168.50.101/24`) communicating with UR3e `192.168.1.102` and UFW ports `50001:50003/tcp`.
   - Unified launch/stop tooling: [`ros2 launch ur3e_bringup cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py) (publishes calibrated Hand-Eye TF and sets `publish_tf:=false` on the RealSense driver) and `Ctrl+C` (`ros2 launch` shutdown).
   - Clean modular Python stack in [`ros2_ws/src/`](../ros2_ws/src/): `ur3e_kinematics.py`, `ur3e_ros_bridge.py`, `ur3e_vision_pipeline.py`, `ur3e_object_servo_controller.py`, `ur3e_gem4_assistant.py`, `ur3e_gripper_2fg7.py`, `ur3e_hand_servo.py`, `ROS 2 modular nodes (`servoing`, `perception`)`, ``perception/ur3e_vision_pipeline.py``.
   - Automated unit and integration test suite: **74/74 passing** ([`ros2_ws/src/servoing/test/test_ur3e_vision.py`](../ros2_ws/src/servoing/test/test_ur3e_vision.py)).
2. **Block B3 — Hand-Eye Calibration & Exact Kinematics:**
   - [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib): translation `[+0.07036, -0.03786, +0.03092] m`, quaternion `[-0.00624, -0.00065, 0.69415, 0.71981]` (yaw `+87.92°` compensated before commanding `J6`).
   - Exact `base_link -> tool0 -> tcp_2fg` kinematics loaded from [`config/my_ur3e_calibration.yaml`](../ros2_ws/src/ur3e_bringup/config/my_ur3e_calibration.yaml).
3. **Blocks B4 & B5 — Perception, Look-Mark-Latch & 100 Hz Visual Servoing:**
   - Multi-dictionary Auto-Detect ArUco (`IPPE_SQUARE` + `RefineLM`), OpenCV contour analyzer with dilation compensation, RGB-only ray-table intersection (`pixel_to_table_3d`), scale-constrained two-view SfM (`sfm_pose_estimator.py`, `379 ms` in `--self-test`), RGB-only YOLOv8 node (`grasp_detector.py`).
   - Safe **Look-Mark-Latch** execution preventing mid-motion target switching, preserving $J_3 < 0, J_5 = +90^\circ$, and enforcing 3D obstacle avoidance boxes.

---

## 3. Operational Launch Manual

### Method 1: All-in-One Launcher (Recommended)

From the project root (`/home/milka/3A_SIGMA/UR3e Project`):

- **Physical UR3e Cell:**
  ```bash
  ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=real
  ```
- **Gazebo Harmonic Simulation:**
  ```bash
  ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=sim
  ```
- **Standalone Vision Studio:**
  ```bash
  ros2 run perception grasp_detector --ros-args -p use_depth:=false
  ```
- **Clean Shutdown:**
  ```bash
  Ctrl+C (in ros2 launch terminal)
  ```

### Method 2: Step-by-Step Terminal Launch (Debugging)

1. **UR3e Driver:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch ur_robot_driver ur_control.launch.py \
       ur_type:=ur3e robot_ip:=192.168.1.102 reverse_ip:=192.168.1.101 \
       kinematics_params_file:="$(pwd)/config/my_ur3e_calibration.yaml" launch_rviz:=false
   ```
   *(On Polyscope Teach Pendant: load the External Control program targeting `192.168.1.101:50002` and press Play ▶.)*
2. **MoveIt 2:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur3e launch_rviz:=false
   ```
3. **Intel RealSense D435 (RGB-only, TF disabled to prevent conflict):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch realsense2_camera rs_launch.py \
       initial_reset:=false enable_color:=true enable_depth:=false \
       publish_tf:=false rgb_camera.color_profile:=640x480x30
   ```
4. **Hand-Eye Static TF (`tool0 -> camera_color_optical_frame`):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 run tf2_ros static_transform_publisher \
       --x 0.070359 --y -0.037861 --z 0.030916 \
       --qx -0.006238 --qy -0.000647 --qz 0.694147 --qw 0.719806 \
       --frame-id tool0 --child-frame-id camera_color_optical_frame
   ```
5. **Interactive MoveIt 2 Cartesian Control:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 "ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py" --interactive
   ```

---

## 4. Key Project Files Overview

| File | Location | Role |
| :--- | :--- | :--- |
| [`ros2 launch ur3e_bringup cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py) | `ros2_ws/src/` | Master launcher (real UR3e / Gazebo `--sim`, Hand-Eye TF, Dual-IP check) |
| `Ctrl+C` (`ros2 launch` shutdown) | `ros2_ws/src/` | Clean shutdown of ROS 2 nodes and GUIs |
| [`ur3e_kinematics.py`](../ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_kinematics.py) | `ros2_ws/src/` | Single source of truth for calibrated URDF FK/Jacobian & Hand-Eye |
| [`ur3e_ros_bridge.py`](../ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_ros_bridge.py) | `ros2_ws/src/` | Unified ROS 2 node (`CameraInfo K+D`, synchronized controller switching) |
| [`ROS 2 modular nodes (`servoing`, `perception`)`](../ros2_ws/src/ROS 2 modular nodes (`servoing`, `perception`)) | `ros2_ws/src/` | Full PyQt5 workcell GUI (joint sliders, HUD, 100 Hz servo, Gemma 4, E-Stop) |
| [`ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py) | `ros2_ws/src/` | Core RGB perception (Auto-ArUco, OpenCV shapes, ray-plane 3D) |
| [`ur3e_object_servo_controller.py`](../ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py) | `ros2_ws/src/` | 100 Hz 4-corner IBVS / PBVS / Hybrid 2.5D controller + CSV logger |
| [`ur3e_gem4_assistant.py`](../ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py) | `ros2_ws/src/` | Grasp contour planner, obstacle-safe multi-seed DLS IK, Look-Mark-Latch FSM & Gemma 4 |
| [`ur3e_gripper_2fg7.py`](../ros2_ws/src/ur3e_bringup/ur3e_bringup/ur3e_gripper_2fg7.py) | `ros2_ws/src/` | XML-RPC client for OnRobot 2FG7 (`:41414`) |
| [`Step1`..`Step5` PDFs](../reports/step1/Step1_UR3e_Report.pdf) | `../reports/step1..5/` | English LaTeX progress mini-reports for Steps 1 to 5 |
