# Technical Reference: Calibration Metrics, Velocity Safety, and Visual Servoing Laws — UR3e Project (ROS 2 Jazzy)

**Version française :** [`DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E.md`](DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E.md)  
**Platform:** Universal Robots UR3e Collaborative Arm (e-Series, 6 DOF)  
**OS & Middleware:** Ubuntu 24.04.5 LTS (Noble Numbat) — **ROS 2 Jazzy Jalisco** (Python 3.12)  
**Vision Sensor:** Intel RealSense D435 mounted **Eye-in-Hand** on `tool0`  
**Repository References:** [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib), [`ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_kinematics.py`](../ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_kinematics.py), [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py), [`ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py`](../ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py), `ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_ros_bridge.py`

---

## 1. Calibration Precision (Intrinsic & Hand-Eye)

### 1.1. Intel RealSense D435 Intrinsic Calibration (Step 1)

The RealSense D435 operates at **$640 \times 480\text{ px}$ @ $30\text{ FPS}$** on `/camera/camera/color/image_raw`. The pinhole projection maps 3D camera-frame points $P_c = [X_c, Y_c, Z_c]^T$ onto image pixels $(u, v)$ as:

$$\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \frac{1}{Z_c} K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} \quad \text{where} \quad K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$$

with Brown-Conrady radial and tangential distortion vector $D = [k_1, k_2, p_1, p_2, k_3]$.

| Intrinsic Parameter | Observed Factory EEPROM (`/camera_info`) | Synthetic Self-Test (`calibrate_camera_intrinsics.py --self-test`, 10 views) | Physical Lab Calibration (20–30 views) |
| :--- | :---: | :---: | :---: |
| **Resolution $(W \times H)$** | $640 \times 480\text{ px}$ | $640 \times 480\text{ px}$ | $640 \times 480\text{ px}$ |
| **Horizontal focal $f_x$** | $603.84\text{ px}$ | $603.02\text{ px}$ | *[To measure]* |
| **Vertical focal $f_y$** | $603.90\text{ px}$ | $603.17\text{ px}$ | *[To measure]* |
| **Principal point $c_x$** | $333.57\text{ px}$ | $334.19\text{ px}$ | *[To measure]* |
| **Principal point $c_y$** | $240.00\text{ px}$ | $240.44\text{ px}$ | *[To measure]* |
| **Distortion $D = [k_1, k_2, p_1, p_2, k_3]$** | Dynamically read via `CameraInfo.d` | Rectified | *[To measure]* |
| **RMSE Reprojection Error** | — | **$0.081\text{ px}$** | *[To measure]* |

- **Metric spatial resolution:** At a typical working depth $Z_c = 350\text{ mm}$, $1\text{ pixel}$ spans $\Delta X = \frac{350}{603.84} \approx \mathbf{0.58\text{ mm/px}}$.

---

### 1.2. Extrinsic Hand-Eye Calibration (${}^{\text{tool0}}T_{\text{cam}}$, Step 2)

For each pose pair $(i, j)$ observing a stationary board in Eye-in-Hand configuration:

$$A_{ij} X = X B_{ij}, \qquad A_{ij} = \left({}^{\text{base}}T_{\text{tool0}}^{(j)}\right)^{-1} {}^{\text{base}}T_{\text{tool0}}^{(i)}, \qquad B_{ij} = {}^{\text{cam}}T_{\text{target}}^{(j)} \left({}^{\text{cam}}T_{\text{target}}^{(i)}\right)^{-1}$$

#### Cell Calibration (`config/ur3e_d435.calib`)

- **Translation ${}^{\text{tool0}}t_{\text{cam}}$:** $[+0.070359,\; -0.037861,\; +0.030916]\text{ m}$ ($\|t\| = 85.70\text{ mm}$)
- **Unit Quaternion $q = [q_x, q_y, q_z, q_w]$:** $[-0.006238,\; -0.000647,\; +0.694147,\; +0.719806]$
- **Euler Angles RPY:** $[-0.57^\circ,\; +0.44^\circ,\; +87.92^\circ]$ *(reflects the lateral wrist bracket rotated nearly $+90^\circ$ relative to the gripper axis $\pm X_{\text{tool0}}$, explicitly compensated by `camera_grasp_angle_to_j6_delta_rad()`).*
- **Rotation matrix ${}^{\text{tool0}}R_{\text{cam}}$:**
  $${}^{\text{tool0}}R_{\text{cam}} = \begin{bmatrix} +0.0363 & -0.9993 & +0.0085 \\ +0.9993 & +0.0363 & +0.0095 \\ -0.0098 & +0.0081 & +0.9999 \end{bmatrix}$$

---

### 1.3. OpenCV `cv2.calibrateHandEye` 5-Solver Benchmark (`calibrate_hand_eye.py`)

Projecting the stationary board into `base_link` for every pose $k$ (${}^{\text{base}}T_{\text{target}}^{(k)} = {}^{\text{base}}T_{\text{tool0}}^{(k)} \cdot X \cdot {}^{\text{cam}}T_{\text{target}}^{(k)}$) yields the translation/rotation spread $(\sigma_t, \sigma_R)$:

| OpenCV Solver | Formulation | Synthetic Self-Test (18 poses, $\sigma_{\text{PnP}}=0.8\text{ mm}, 0.15^\circ$) | Diff vs `.calib` | Physical Cell Data |
| :--- | :--- | :---: | :---: | :--- |
| **`CALIB_HAND_EYE_PARK`** | Lie algebra $\mathfrak{so}(3)$ + LS translation | **$0.935\text{ mm}$ / $0.149^\circ$** | **$0.532\text{ mm}$ / $0.126^\circ$** | *[Run on 15–25 real poses]* |
| **`CALIB_HAND_EYE_HORAUD`** | Unit-quaternion nonlinear optimization | $0.936\text{ mm}$ / $0.149^\circ$ | $0.533\text{ mm}$ / $0.127^\circ$ | *[Run on 15–25 real poses]* |
| **`CALIB_HAND_EYE_TSAI`** | Decoupled axis-angle + linear system | $0.938\text{ mm}$ / $0.149^\circ$ | $0.623\text{ mm}$ / $0.141^\circ$ | *[Run on 15–25 real poses]* |
| **`CALIB_HAND_EYE_DANIILIDIS`** | Dual quaternions (coupled SVD) | $0.946\text{ mm}$ / $0.149^\circ$ | $0.629\text{ mm}$ / $0.142^\circ$ | *[Run on 15–25 real poses]* |
| **`CALIB_HAND_EYE_ANDREFF`** | Linear Kronecker product | $1.196\text{ mm}$ / $0.149^\circ$ | $2.812\text{ mm}$ / $0.126^\circ$ | *[Run on 15–25 real poses]* |

---

## 2. ArUco & Object Pose Estimation (Step 3)

### 2.1. ArUco 6D Pose (`ArucoCalibrationDetector`)
- **Multi-dictionary Auto-Detect:** scans `4x4`, `5x5`, `6x6`, `7x7` (including `DICT_5X5_1000` marker `#582`).
- **Sub-pixel & nonlinear PnP:** `CORNER_REFINE_SUBPIX` $\rightarrow$ `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` $\rightarrow$ `cv2.solvePnPRefineLM`.

### 2.2. Three Perception Methods Comparison (RGB-Only)

| Criterion | 1. Classical OpenCV (`GeometricShapeDetector`) | 2. Deep Learning (`grasp_detector.py` — YOLOv8) | 3. Structure-from-Motion (`sfm_pose_estimator.py`) |
| :--- | :--- | :--- | :--- |
| **Algorithm** | Circular HSV mask + Canny + Moments + PCA / `minAreaRect` + ray-table intersection (`pixel_to_table_3d`) | YOLOv8 inference (`models/best_kaagle_10mars.pt`) + RGB-only ray-plane projection (`use_depth:=false`) + TF `base_link` | Two-view `SIFT`/`ORB` + Essential Matrix (RANSAC) + DLT triangulation + kinematic baseline scale + Bundle Adjustment |
| **Measured CPU Runtime** | **$3.47\text{ ms}$** ($640\times 480$, 8 shapes); ArUco: **$0.71\text{ ms}$** | Hardware-dependent (*[benchmark with final object weights]*) | **$379.0\text{ ms}$** in `--self-test` ($453$ matches, $405$ inliers, $60$ BA points) |
| **3D Localization Accuracy** | Sub-pixel `center_f_px` ray-plane; *[measure on physical target]* | Depends on trained weights; *[measure on physical target]* | Synthetic self-test: reproj. **$0.0445\text{ px}$**, $|\Delta Z_{\text{base}}| = \mathbf{0.66\text{ mm}}$; *[real test pending]* |
| **Real-Time (30–100 Hz)** | **YES** | **YES** (with GPU / ONNX) | **NO (Offline only)** — Step 3 comparison |

---

## 3. Velocity Limits, Safety Bounds & 100 Hz Visual Servoing (Steps 1 & 4)

| Joint / Frame | ROS 2 Joint Name | Physical Range | Rated UR3e Max Speed | Studio Clamped Max Speed | Software Limits (`DEFAULT_SAFE_LIMITS_DEG` / `OBJECT_SERVO_SAFE_LIMITS_DEG`) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **J1 — Base** | `shoulder_pan_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J2 — Shoulder** | `shoulder_lift_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-170.0^\circ, \; -10.0^\circ]$ (`ur3e_hand_servo.py`) / $[-170.0^\circ, \; +5.0^\circ]$ (`OBJECT_SERVO_SAFE_LIMITS_DEG`) |
| **J3 — Elbow** | `elbow_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-150.0^\circ, \; +150.0^\circ]$ |
| **J4 — Wrist 1** | `wrist_1_joint` | $\pm 360^\circ$ | $\pm 360^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J5 — Wrist 2** | `wrist_2_joint` | $\pm 360^\circ$ | $\pm 360^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J6 — Wrist 3** | `wrist_3_joint` | $\pm 360^\circ$ | $\pm 360^\circ/\text{s}$ | **$18.0^\circ/\text{s}$** | $[-350.0^\circ, \; +350.0^\circ]$ |

### Closed-Loop Benchmark (`benchmark_step4_servo.py`, 100 Hz Kinematic Simulation)

| Metric | 4-Corner IBVS ($L_s \in \mathbb{R}^{8\times 6}$) | 3D PBVS + Attitude Reg. | Hybrid 2.5D (2D + $\ln(Z/Z^*)$ + Attitude) |
| :--- | :---: | :---: | :---: |
| **Error Space** | 2D image plane (4 corners) | 3D Cartesian $(X, Y, Z, R_x, R_y, \text{yaw})$ | Mixed 2D $(u, v) + \Delta Z + (R_x, R_y, \text{yaw})$ |
| **Convergence (`benchmark_step4_servo.py`)** | **Yes** ($452$ steps / **$4.51\text{ s}$**) | **Yes** ($450$ steps / **$4.49\text{ s}$**) | **Yes** ($442$ steps / **$4.41\text{ s}$**) |
| **Final Image Error** | **$1.591\text{ px}$** | $1.988\text{ px}$ | $1.985\text{ px}$ |
| **Final Depth Error $\Delta Z$** | **$+0.80\text{ mm}$** | $+1.07\text{ mm}$ | $+0.90\text{ mm}$ |
| **Final Yaw Error** | **$-0.25^\circ$** | $-0.29^\circ$ | $-0.31^\circ$ |
| **Residual Tilt Error** | $1.23^\circ$ | $0.70^\circ$ | **$0.64^\circ$** |
| **3D Straightness Ratio** | **$1.025$** | $1.040$ | $1.069$ |
| **Physical UR3e Trials** | *[Record via `ServoBenchmarkLogger`]* | *[Record via `ServoBenchmarkLogger`]* | *[Record via `ServoBenchmarkLogger`]* |

---

## 4. Ubuntu 22.04 (ROS 2 Humble) $\rightarrow$ Ubuntu 24.04 (ROS 2 Jazzy) Migration Log

1. **Fixed OpenCV 4.6 Python 3.12 ArUco `SIGSEGV`:** compatibility layer `create_aruco_detector_parameters()` + `_ArucoDetectorCompat` in [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py) (**74/74 unit tests passing**).
2. **Launcher & ROS 2 Jazzy compatibility:** `/opt/ros/jazzy/setup.bash`, `use_mock_hardware:=true`, and automatic static Hand-Eye TF broadcast in [`ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py).
3. **Gazebo Harmonic & Xacro migration:** migrated [`ros2_ws/src/ur_sim/`](ros2_ws/src/ur_sim/), [`ros2_ws/src/ur_moveit/`](ros2_ws/src/ur_moveit/), and `Universal_Robots_ROS2_Description` plugins to `gz_ros2_control` and `gz.msgs.Clock`.
4. **`pymoveit2` resolution & RGB-only YOLO node:** updated path resolution for refactored `ros2_ws/src/` and defaulted [`ros2_ws/src/ur_sim/scripts/grasp_detector.py`](ros2_ws/src/ur_sim/scripts/grasp_detector.py) to RGB-only ray-plane projection (`use_depth:=false`).
