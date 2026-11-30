# Deep Learning (`dl/`) — Track R4 (Mohamed Taher GUERBEJ)

> [!WARNING]
> **Environment:** All code runs under **Ubuntu 24.04.5 LTS** with **ROS 2 Jazzy Jalisco** (Python 3.12) and OpenCV 4.6+.  
> Per [`CONTRIBUTING.md`](../CONTRIBUTING.md) and [`Project-3A.pdf`](../docs/Project-3A.pdf), **datasets, rosbags, videos, and trained weights (`.pt`, `.pth`, `.onnx`, `.engine`) are NOT stored in Git** — keep them on the shared Google Drive and link them here.

## Implemented Components

- **RGB-only ROS 2 YOLOv8 Inference Node:** [`ros2_ws/src/perception/perception/grasp_detector.py`](../ros2_ws/src/perception/perception/grasp_detector.py) (also installed in `ros2_ws/src/ur_sim/scripts/grasp_detector.py`).
  - Defaults to **`use_depth:=false` (RGB-only)** per `Project-3A.pdf`: reads `/camera/camera/color/image_raw` + `/camera/camera/color/camera_info`, unwarps pixels using $(K, D)$, and intersects the optical ray with the table plane $Z = Z_{\text{table}}$ via `tf2` (`base_link <- camera_color_optical_frame`).
  - Publishes 3D grasp coordinates (`geometry_msgs/PointStamped`) on `/shoe_detector/grasp_point_base`.

## Remaining R4 Tasks (`dl/`)

- [ ] Annotate the final graspable object dataset (store images/labels on Drive / `data/dataset/`, ignored by Git).
- [ ] Train/fine-tune YOLOv8 detector and save weights on Drive (`model_path:=/path/to/best.pt`).
- [ ] Benchmark **OpenCV vs YOLOv8** (precision, recall, latency, occlusion/lighting robustness) for [`reports/step3/`](../reports/step3/Step3_UR3e_Report.pdf).
- [ ] Add DL 6D pose estimation comparison against OpenCV PnP and SfM (`perception/sfm_pose_estimator.py`).
