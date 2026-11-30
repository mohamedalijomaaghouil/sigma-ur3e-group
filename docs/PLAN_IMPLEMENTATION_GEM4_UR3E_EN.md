# Implementation Plan: Adapting GEM-4 (*Gemma Embodied 4 Physical Assistance*) to the UR3e + RealSense D435 Cell (ROS 2 Jazzy)

> [!WARNING]
> **Environment:** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — standalone Studio GUIs and `.sh` scripts are excluded from this GitHub repository.


**Version française :** [`PLAN_IMPLEMENTATION_GEM4_UR3E.md`](PLAN_IMPLEMENTATION_GEM4_UR3E.md)  
**Target Reference Video:** [GEM-4: Gemma Embodied 4 Physical Assistance](https://youtu.be/OhaIA3bYwmg)  
**Target Platform:** Universal Robots UR3e + OnRobot 2FG7 + Intel RealSense D435 (Eye-in-Hand) under Ubuntu 24.04 LTS / ROS 2 Jazzy  
**Goal:** Replace manual hand-tilt teleoperation with a **Vision- and Language-Guided Physical Assistance Architecture (VLA / GEM-4)** while fulfilling every step of `Project-3A.pdf`.

> **Implementation Status Update:** Phases 1 and 2 (together with the safe **Look-Mark-Latch** and obstacle-avoidance pipeline) have been implemented inside [`ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py`](../ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py), [`ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py`](../ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py), [`ros2_ws/src/ur3e_bringup/ur3e_bringup/ur3e_gripper_2fg7.py`](../ros2_ws/src/ur3e_bringup/ur3e_bringup/ur3e_gripper_2fg7.py), and integrated into `ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_ros_bridge.py`. Offline `MimicRec` episode recording (`ur3e_mimic_recorder.py`) was replaced by `ServoBenchmarkLogger` CSV logging in `ur3e_object_servo_controller.py` and `benchmark_step4_servo.py`.

---

## 1. Analysis of GEM-4 Architecture

The GEM-4 architecture rests on **4 technical pillars**:
1. **Local VLA (Vision-Language-Action) Interface:** combines high-level operator intent (text/voice commands backed by local Gemma 4 via Ollama + fast deterministic parser) with real-time camera detections to select the target and action plan.
2. **Egocentric Wrist-Mounted Perception (Eye-in-Hand):** the RealSense D435 mounted on `tool0` detects ArUco markers, OpenCV geometric contours, or YOLOv8 detections in RGB-only mode.
3. **Hybrid Physical Execution (100 Hz Visual Servoing + Obstacle-Safe Cartesian Motion):**
   - **Closed-loop alignment (4-corner IBVS / PBVS / Hybrid 2.5D at 100 Hz via `speedj`)** or **stationary Look-Mark-Latch** (latching 3D base coordinates + jaw width + Hand-Eye `J6` angle while still so gripper occlusion or background clutter cannot cause target switching mid-motion).
   - **Physical grasping & placement:** linear Cartesian paths with exact OnRobot 2FG7 TCP offset `(-2.41, +2.77, +146.95) mm` and link-segment obstacle checks.
4. **Telemetry & Benchmarking:** synchronized CSV logging (`ServoBenchmarkLogger`) of pixel error, 3D pose error, yaw error, and joint velocities for Step 4 & Step 5 analysis.

---

## 2. Why Pivot from Hand-Tilt Control to Object-Centric VLA?

Hand-tilt visual servoing proved experimentally that the 100 Hz `forward_velocity_controller` (`speedj`) + image Jacobian pipeline works cleanly on the UR3e, but steering joints by tilting a hand acts merely as a gesture joystick. Three direct tracks leverage the exact same real-time engine for Project 3A:

| Track | Reused / Replaced Component | Contribution to GEM-4 & Project 3A |
| :--- | :--- | :--- |
| **Track 1: Object Visual Servoing (IBVS / PBVS / Hybrid 2.5D)** | Connect `ObjectTarget` error (ArUco 4 corners, OpenCV shapes, YOLO) to the 100 Hz DLS Jacobian controller (`ur3e_object_servo_controller.py`). | Directly satisfies **Step 4** closed-loop comparison on graspable targets. |
| **Track 2: Multimodal VLA Intent + Contour Analysis** | `Gemma4AgentClient` (Ollama `gemma4:e4b` + deterministic parser) + `analyze_target_grasp_contour()` + **Look-Mark-Latch** (`ur3e_gem4_assistant.py`). | Reproduces language-guided physical assistance while preventing mid-motion target drift near cell obstacles. |
| **Track 3: Benchmark Logging & Handover Scenarios** | `ServoBenchmarkLogger` + [`benchmark_step4_servo.py`](../ros2_ws/src/servoing/servoing/benchmark_step4_servo.py) CSV/plot export. | Produces reproducible figures and metrics for Step 4 and Step 5 LaTeX reports. |

---

## 3. Modular Pipeline Overview

```text
User Request (Gemma 4 NL Prompt / Studio Mark & Grasp Buttons)
        │
        ▼
Module 1: RGB-Only Perception (ur3e_vision_pipeline.py)
  • Multi-dict ArUco (IPPE_SQUARE + RefineLM), OpenCV Contours, or YOLOv8
  • Undistorted ray-table intersection (CameraInfo K + D)
        │
        ▼
Module 2: Contour Grasp Analysis & Stationary Latching (ur3e_gem4_assistant.py)
  • Look-Mark-Latch (3+ stationary views, obstacle-box filtering)
  • Hand-Eye R_TOOL0_CAM_CALIB jaw-axis -> J6 transformation
        │
        ▼
Module 3: Control Execution
  • Closed-loop 100 Hz Servo: 4-corner IBVS / PBVS / Hybrid 2.5D
  • Open-loop Pick-and-Move: Multi-seed DLS IK + link collision check + 2FG7 XML-RPC
        │
        ▼
Module 4: Benchmark & Logging (ServoBenchmarkLogger / benchmark_step4_servo.py)
```
