# ur3e_perception

Shared perception for both visual servoing groups (IBVS = Group A, PBVS = Group B): object detection and 2D geometric features behind one interface. Theory, design and results: [docs/PERCEPTION.md](../../../docs/PERCEPTION.md).

Status (30/11/2026): **ArUco detection implemented**; validated on **synthetic** images and in first **physical** tests (laptop webcam; D435 through ROS 2). No robot yet. Classical cap detection: **method A (HSV) implemented** (01/12/2026, [docs/CAP_DETECTION.md](../../../docs/CAP_DETECTION.md)); methods B/C and deep learning: not started.

| Path | Content |
| --- | --- |
| `ur3e_perception/core/detection.py` | Common interface: `Detection` (optional bbox, centre, keypoints, contour, mask, area), `DetectionFrame`, `select_target`, `TargetMonitor` (explicit loss, never reuses a detection) |
| `ur3e_perception/core/aruco.py` | ArUco detector (OpenCV ≥ 4.7 `ArucoDetector` and the older API of apt OpenCV 4.5.4) |
| `ur3e_perception/core/geometry2d.py` | Diagonal intersection, polygon area, convexity, bounding box |
| `ur3e_perception/core/visualization.py` | Overlay: marker outline, numbered corners, centre, status, latency |
| `ur3e_perception/core/synthetic.py` | Synthetic marker images with exact ground truth and image degradations |
| `ur3e_perception/core/frame_sources.py` | Still images, video file, webcam (no ROS) |
| `ur3e_perception/nodes/aruco_detector.py` | ROS 2 node |
| `ur3e_perception/scripts/aruco_offline.py` | Same pipeline without ROS; writes annotated images, CSV, summary |
| `ur3e_perception/core/hsv_cap.py` | Cap detection method A (HSV colour + region recovery A0/A1/A2), colour profiles, `CapResult` with colour and recovered masks |
| `ur3e_perception/core/cap_eval.py` | Shared evaluation protocol for all cap detectors (registry `METHODS`, datasets/folders, optional `labels.yaml`, metrics, overlay sheet) |
| `ur3e_perception/nodes/hsv_tuner.py` | Interactive HSV tuner on the live camera (trackbars, pixel inspection, masks, save YAML, record raw + annotated) |
| `ur3e_perception/scripts/cap_eval.py` | `cap_eval` CLI |
| `config/cap_profiles/*.yaml` | Cap colour profiles (tuned on the D435; `dark_blue_cap.yaml` = current bottle) |
| `config/aruco.yaml` | Defaults: `DICT_4X4_50`, target ID 0 (the physical cube); no marker size (TO MEASURE, not needed for detection) |

## ROS 2 interface

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| in | `/camera/color/image_raw` (`image_topic`) | `sensor_msgs/Image` | Raw image; `camera_info` is **not** needed for detection |
| out | `/perception/detections` | `vision_msgs/Detection2DArray` | Every decoded marker (D5); `id` = marker ID, `class_id` = `aruco_marker`, score 1.0 = decoded; empty = none |
| out | `/perception/aruco/target_corners` | `geometry_msgs/PolygonStamped` | **Proposed** (not yet in architecture.md): 4 ordered target corners in raw pixels; **empty polygon** when the target is missing or ambiguous |
| out | `/perception/aruco/debug_image` | `sensor_msgs/Image` (bgr8) | Overlay, only computed when someone subscribes |

All outputs carry the header (stamp, `frame_id`) of the input image.

## Commands

```bash
# unit tests (no ROS needed)
cd ros2_ws/src/ur3e_perception && python3 -m pytest -q test
python3 -s -m pytest -q test    # same tests with apt OpenCV 4.5.4 (legacy ArUco API)

# build; camera + detector in one launch (the profile is an argument; 640,480,60 is the fastest profile verified at 60 Hz)
cd ros2_ws && colcon build --packages-select ur3e_perception ur3e_bringup --symlink-install && source install/setup.bash
ros2 launch ur3e_bringup perception.launch.py color_profile:=640,480,60
# detector alone (camera started separately)
ros2 run ur3e_perception aruco_detector --ros-args --params-file src/ur3e_perception/config/aruco.yaml
ros2 run rqt_image_view rqt_image_view /perception/aruco/debug_image

# without ROS: photos of the cube, a video, or the laptop webcam
ros2 run ur3e_perception aruco_offline --images <file|folder> --out <new folder> --data-kind physical
ros2 run ur3e_perception aruco_offline --video clip.mp4 --out <new folder> --save-video --data-kind physical
ros2 run ur3e_perception aruco_offline --webcam 0 --show --max-frames 300 --out <new folder> --data-kind physical
```
