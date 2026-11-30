# Guide and Architecture: 3A Project — Vision-Based Robotic Application (UR3e)

> [!WARNING]
> **Environment:** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — standalone Studio GUIs and `.sh` scripts are excluded from this GitHub repository.


**Version française :** [`PROJET_3A_VISION_UR3E.md`](PROJET_3A_VISION_UR3E.md)  
**Project:** Vision-Based Robotic Application  
**Robot:** Universal Robots UR3e (ROS 2 Jazzy Jalisco — Ubuntu 24.04 LTS)  
**Sensor:** Intel RealSense D435 Camera (RGB-only / Eye-in-Hand Mode)  
**Academic Year:** 2026–2027  

---

## 1. Project Overview

The objective of this project is to design and implement an intelligent robotic system capable of:
1. Perceiving its environment through a wrist-mounted camera (*eye-in-hand*).
2. Detecting and estimating the 6D pose of graspable objects and visual fiducial markers (ArUco).
3. Controlling robot motion in closed loop (*Visual Servoing*) and planning collision-free trajectories with MoveIt 2.
4. Executing an autonomous vision-guided pick-and-place application.

Prior work from Lab 1 (TP1) and adaptation of the UR5e robotic suite to the UR3e provide the software foundation for this system.

---

## 2. Step-by-Step Roadmap (Methodology Breakdown)

### Step 1: Materials Utilization & Camera Calibration
* **Image Acquisition:**
  - ROS 2 driver: `ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=false rgb_camera.color_profile:=640x480x30`
  - Live monitoring and verification in `ros2_ws/src/perception/` & `ros2_ws/src/servoing/` (30 FPS).
* **Intrinsic Calibration:**
  - Pinhole model with intrinsic matrix $K$ and radial/tangential distortion vector $D$:
    $$K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}, \quad D = [k_1, k_2, p_1, p_2, k_3]$$
  - Experimental validation via OpenCV ([`ros2_ws/src/calibration/calibration/calibrate_camera_intrinsics.py`](../ros2_ws/src/calibration/calibration/calibrate_camera_intrinsics.py)) against factory EEPROM intrinsics published on `/camera/camera/color/camera_info`.
* **Joint and Cartesian Velocity Control:**
  - ROS 2 `scaled_joint_trajectory_controller` and `forward_velocity_controller` (`speedj` at 100 Hz).

---

### Step 2: System Setup & Hand-Eye Calibration
* **Problem:** Determine the rigid transform $T_{\text{tool0}}^{\text{camera}}$ linking the robot end-effector flange (`tool0`) to the camera optical frame (`camera_color_optical_frame`).
* **Method:** Homogeneous equation $A X = X B$ benchmarked across 5 OpenCV solvers (`TSAI`, `PARK`, `HORAUD`, `ANDREFF`, `DANIILIDIS`) in [`ros2_ws/src/calibration/calibration/calibrate_hand_eye.py`](../ros2_ws/src/calibration/calibration/calibrate_hand_eye.py).
* **Integrated Cell Calibration:**
  - Stored in [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib):
    - Translation: $[+0.07036\text{ m}, -0.03786\text{ m}, +0.03092\text{ m}]$
    - Quaternion: $[q_x=-0.00624, q_y=-0.00065, q_z=0.69415, q_w=0.71981]$
  - Defined in [`ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro`](../ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro) and automatically broadcast as a static TF transform by [`ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py):
    ```bash
    ros2 run tf2_ros static_transform_publisher --x 0.070359 --y -0.037861 --z 0.030916 --qx -0.006238 --qy -0.000647 --qz 0.694147 --qw 0.719806 --frame-id tool0 --child-frame-id camera_color_optical_frame
    ```

---

### Step 3: Perception & 6D Pose Estimation
* **Object Detection (OpenCV vs Deep Learning):**
  1. *Classical OpenCV:* circular HSV color segmentation, Canny edges, contour extraction, and PCA / oriented bounding boxes (*OBB*) inside [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py).
  2. *Deep Learning:* YOLOv8 detector node ([`ros2_ws/src/ur_sim/scripts/grasp_detector.py`](ros2_ws/src/ur_sim/scripts/grasp_detector.py)) operating in RGB-only mode by default (`use_depth:=false`) with weights stored in [`models/`](models/).
* **6D Pose Estimation:**
  1. *ArUco Markers:* Multi-dictionary Auto-Detect + `solvePnPGeneric` (`SOLVEPNP_IPPE_SQUARE`) + `solvePnPRefineLM` (e.g., marker ID #582).
  2. *Objects:* RGB-only ray-table intersection (`pixel_to_table_3d`), offline two-view Structure-from-Motion ([`ros2_ws/src/perception/perception/sfm_pose_estimator.py`](../ros2_ws/src/perception/perception/sfm_pose_estimator.py)), and planned Deep Learning pose comparison.

---

### Step 4: Control & Visual Servoing
* **Open-Loop Control:**
  - MoveIt 2 Cartesian planning via [`ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py`](../ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py) and Look-Mark-Latch obstacle-aware FSM in [`ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py`](../ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py).
* **Closed-Loop Control (Visual Servoing at 100 Hz):**
  1. *4-Corner IBVS (Image-Based Visual Servoing):* Full-rank $8\times 6$ interaction matrix $L_s$ over normalized corner coordinates $(x_k, y_k)$:
     $$\dot{s} = L_s \cdot v_c, \quad v_c = -\lambda L_s^+ (s - s^*)$$
  2. *PBVS (Position-Based Visual Servoing):* 3D Cartesian pose error with vertical optical-axis regulation.
  3. *Hybrid Visual Servoing (2.5D):* Decouples 2D image-plane centering $(x_n, y_n)$ from logarithmic depth $\ln(Z/Z^*)$ and 3D orientation $\theta u$.

---

### Step 5: Application Scenario & Final Demonstration
* Proposed scenario: **Vision- and Language-Guided Autonomous Sorting & Transfer over a Cluttered Workstation**.
* Safe operational cycle (*Look-Mark-Latch*):
  1. Start in `Home` / `Obs_Table` observation posture.
  2. Mark and lock target 3D pose & jaw width while stationary (`MARKED_LATCHED`).
  3. Optional closed-loop centering (`IBVS` / `PBVS` / `Hybrid 2.5D`).
  4. Obstacle-checked Pre-Grasp approach with Hand-Eye compensated `J6` wrist yaw.
  5. Linear Cartesian descent & OnRobot 2FG7 grasp.
  6. Safe lift, transfer, placement clear of Dell monitor / PLC / conveyor, and return.

---

## 3. Quick Launch Commands

```bash
# Launch complete UR3e workcell + Robot Studio GUI
ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=real

# Interactive MoveIt 2 Cartesian control
python3 "ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py" --interactive

# Standalone Vision Studio diagnostics
ros2 run perception grasp_detector --ros-args -p use_depth:=false

# Run full automated unit & integration test suite (74 tests)
python3 "ros2_ws/src/servoing/test/test_ur3e_vision.py"
```
