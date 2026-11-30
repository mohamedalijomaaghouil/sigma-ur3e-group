# Setup — Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco

> [!WARNING]
> **Mandatory Operating System & ROS 2 Version:**  
> This workspace is developed and verified exclusively on **Ubuntu 24.04.5 LTS (Noble Numbat)** with **ROS 2 Jazzy Jalisco** (Python 3.12), **Gazebo Harmonic**, and **OpenCV 4.6+** (matching the `cv2.aruco` API shim in `perception/ur3e_vision_pipeline.py`).  
> Do **not** use ROS 2 Humble or ROS 1; package names (`ros-jazzy-*`), Gazebo simulation (`gz_sim`), and `pymoveit2` signatures assume ROS 2 Jazzy.

---

## 1. Dependencies (Ubuntu 24.04.5 LTS / ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y \
    ros-jazzy-ur \
    ros-jazzy-ur-description \
    ros-jazzy-ur-moveit-config \
    ros-jazzy-realsense2-camera \
    ros-jazzy-moveit \
    ros-jazzy-ros-gz \
    ros-jazzy-xacro \
    python3-colcon-common-extensions \
    python3-scipy \
    python3-opencv
```

*(Note: `pip` Python 3.12 packages inside PEP 668 Ubuntu 24.04 should be installed via `apt`, e.g. `python3-opencv`, `python3-scipy`, or a `--system-site-packages` venv for `mediapipe` / `ultralytics`.)*

---

## 2. Build the ROS 2 Workspace (`ros2_ws`)

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Verify the full headless suite (**74 unit tests**, including xacro expansion, kinematics, SfM, hand-eye, IBVS/PBVS/2.5D, and Look-Mark-Latch FSM):

```bash
python3 ros2_ws/src/servoing/test/test_ur3e_vision.py
```

---

## 3. Run Workcell Nodes (without Studio GUIs or `.sh` wrappers)

> [!NOTE]
> Standalone Studio GUIs and `.sh` convenience scripts are intentionally excluded from this repository. All subsystems launch directly via native ROS 2 commands below.

| Mode / What | Command (after `source /opt/ros/jazzy/setup.bash` & `source ros2_ws/install/setup.bash`) |
| --- | --- |
| **Full cell — Mock UR3e + MoveIt 2 + RealSense D435 (RGB-only) + Hand-Eye TF2 + RViz** | `ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=mock` |
| **Full cell — Gazebo Harmonic simulation + MoveIt 2** | `ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=sim` |
| **Full cell — Real UR3e (`192.168.1.102`) + MoveIt 2 + RealSense (`publish_tf:=false`) + Hand-Eye TF2** | `ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=real robot_ip:=192.168.1.102` |
| **RealSense D435 standalone (RGB-only)** | `ros2 launch realsense2_camera rs_launch.py enable_depth:=false rgb_camera.color_profile:=640x480x30 publish_tf:=false` |
| **Interactive MoveIt 2 Cartesian control (`pymoveit2`)** | `ros2 run servoing ur3e_cartesian_moveit --interactive` |
| **MoveIt 2 Pick-and-Place + OnRobot 2FG7 (`:41414`)** | `ros2 run ur_sim pick_and_place_grasp.py` |
| **YOLOv8 RGB-only detector (`use_depth:=false`)** | `ros2 run perception grasp_detector --ros-args -p use_depth:=false -p model_path:=/path/to/best.pt` |
| **Intrinsic calibration self-test (Step 1)** | `ros2 run calibration calibrate_camera_intrinsics --self-test` |
| **Hand-Eye 5-solver self-test (Step 2)** | `ros2 run calibration calibrate_hand_eye --self-test` |
| **SfM two-view 6D pose self-test (Step 3)** | `ros2 run perception sfm_pose_estimator --self-test` |
| **IBVS vs PBVS vs Hybrid 2.5D benchmark (Step 4)** | `ros2 run servoing benchmark_step4_servo` |
