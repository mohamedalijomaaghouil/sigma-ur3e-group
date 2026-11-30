#!/usr/bin/env python3
"""B3 - VALIDATION of the hand-eye result on NEW poses (not used for the calibration).

Idea: the board does not move. From the calibration samples we know where the board is in the
robot base frame (T_base_board = T_base_tcp * X * T_cam_board, averaged). At a new robot pose we can
then PREDICT where the board must appear in the image:
    T_cam_board_pred = X^-1 * T_base_tcp^-1 * T_base_board
and compare with what the camera really sees (chessboard corners + PnP):
  - reprojection error of the 54 predicted corners vs detected corners (px)
  - 3D error of the board centre, predicted vs PnP, in the camera frame (mm)

  python3 handeye_validate.py --dry-run     # plans and checks the poses, robot does NOT move
  python3 handeye_validate.py               # moves (asks for ENTER first, hand on the E-stop)
Same safety as handeye_auto.py: random poses around the board, IK + self-collision/camera/table check
on the whole joint path, start pose between targets, abort on protective stop or stalled camera.
"""
import argparse
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import rtde_control
import rtde_receive
import yaml
from rclpy.executors import SingleThreadedExecutor
from scipy.spatial.transform import Rotation

from handeye_auto import detect, plan_random
from handeye_collect import Camera, pose_to_mat
from ur_ik import collision, fk, path_collision


def mean_transform(Ts):
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    R = Rotation.from_matrix([T[:3, :3] for T in Ts]).mean().as_matrix()
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--robot-ip", default="192.168.1.102")
    p.add_argument("--calib", default="data/calib_images/calibration_result.yaml")
    p.add_argument("--handeye", default="data/handeye_30nov/handeye_result.yaml")
    p.add_argument("--samples", default="data/handeye_30nov/samples.yaml", help="calibration samples")
    p.add_argument("--out", default="data/handeye_30nov_validation")
    p.add_argument("--n", type=int, default=8, help="number of validation poses")
    p.add_argument("--seed", type=int, default=7, help="different from the calibration run (0)")
    p.add_argument("--square", type=float, default=21.0)
    p.add_argument("--cols", type=int, default=9)
    p.add_argument("--rows", type=int, default=6)
    p.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    p.add_argument("--speed", type=float, default=0.25)
    p.add_argument("--acc", type=float, default=0.3)
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args()

    cal = yaml.safe_load(open(args.calib))
    K, D = np.array(cal["K"]), np.array(cal["D"])
    X = np.array(yaml.safe_load(open(args.handeye))["X_tool0_cam"])
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square / 1000.0
    centre = np.append(objp.mean(axis=0), 1.0)

    # board in the base frame, from the calibration samples only
    S = yaml.safe_load(open(args.samples))
    T_base_board = mean_transform([np.array(s["T_base_tool0"]) @ X @ np.array(s["T_cam_board"]) for s in S])
    print(f"Board in base (from {len(S)} calibration samples): "
          f"{np.round(T_base_board[:3, 3] * 1000, 1)} mm")

    rclpy.init()
    cam = Camera(args.image_topic)
    ex = SingleThreadedExecutor()
    ex.add_node(cam)
    threading.Thread(target=ex.spin, daemon=True).start()
    rr = rtde_receive.RTDEReceiveInterface(args.robot_ip)
    rc = None
    results = []

    def measure(tag):
        """Compare predicted and detected board at the current robot pose."""
        t_still = time.time()
        time.sleep(0.2)
        img, t_img = cam.get()
        if img is None or t_img < t_still:
            raise SystemExit("Camera stopped sending images. ABORTED.")
        det = detect(img, pattern, objp, K, D)
        if det is None:
            print(f"   {tag}: board not visible, skipped")
            return
        T_cb, pnp = det
        T_tcp = pose_to_mat(rr.getActualTCPPose())
        T_pred = np.linalg.inv(X) @ np.linalg.inv(T_tcp) @ T_base_board
        rvec = cv2.Rodrigues(T_pred[:3, :3])[0]
        proj, _ = cv2.projectPoints(objp, rvec, T_pred[:3, 3], K, D)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, pattern, None)
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        px = np.linalg.norm(proj.reshape(-1, 2) - corners.reshape(-1, 2), axis=1)
        mm = np.linalg.norm((T_pred @ centre)[:3] - (T_cb @ centre)[:3]) * 1000
        deg = np.degrees(Rotation.from_matrix(T_pred[:3, :3].T @ T_cb[:3, :3]).magnitude())
        dist = np.linalg.norm((T_cb @ centre)[:3]) * 1000
        name = f"val_{len(results):03d}.png"
        vis = img.copy()
        for (u, v), (a, b) in zip(proj.reshape(-1, 2), corners.reshape(-1, 2)):
            cv2.circle(vis, (int(round(a)), int(round(b))), 5, (0, 255, 0), 2)   # detected: green
            cv2.drawMarker(vis, (int(round(u)), int(round(v))), (0, 0, 255), cv2.MARKER_CROSS, 10, 2)  # predicted: red
        cv2.imwrite(os.path.join(args.out, name), vis)
        results.append({"image": name, "pose": tag, "reproj_mean_px": float(px.mean()),
                        "reproj_max_px": float(px.max()), "centre_err_mm": float(mm),
                        "rot_err_deg": float(deg), "board_distance_mm": float(dist),
                        "pnp_rms_px": float(pnp), "q": [float(v) for v in rr.getActualQ()]})
        print(f"   {tag}: reproj {px.mean():.2f} px (max {px.max():.2f}), centre {mm:.1f} mm, "
              f"rot {deg:.2f} deg, board at {dist:.0f} mm")

    try:
        time.sleep(1.0)
        img, _ = cam.get()
        if img is None:
            raise SystemExit("No camera image: is the RealSense node running?")
        det = detect(img, pattern, objp, K, D)
        if det is None:
            raise SystemExit("Board not visible from the start pose.")
        T_cb0, _ = det
        start_q = rr.getActualQ()
        T_tcp0 = pose_to_mat(rr.getActualTCPPose())
        OFF = np.linalg.inv(fk(start_q)) @ T_tcp0
        table_z = (T_tcp0 @ X @ T_cb0)[2, 3]
        if collision(start_q, table_z):
            raise SystemExit(f"Start pose too close to the robot/table ({collision(start_q, table_z)}).")
        chosen, n_ok, _ = plan_random(T_tcp0, X, T_cb0, objp, K, OFF, start_q, table_z,
                                      keep=args.n, seed=args.seed)
        print(f"{n_ok}/400 random poses are safe; keeping {len(chosen)} for validation")
        for i, (T, q) in enumerate(chosen):
            print(f"  pose {i}: max joint change {np.degrees(np.max(np.abs(np.array(q) - start_q))):.0f} deg")
        if args.dry_run:
            print("Dry run: robot did NOT move.")
            return

        os.makedirs(args.out, exist_ok=True)
        print("-> start pose")
        measure("start")
        input("\nHand on the EMERGENCY STOP. Press ENTER to start (Ctrl+C to cancel)... ")
        rc = rtde_control.RTDEControlInterface(args.robot_ip)   # needs REMOTE mode
        for i, (T, q) in enumerate(chosen):
            q = list(q)
            if not rc.isJointsWithinSafetyLimits(q):
                print(f"  pose {i}: outside the robot safety limits, skipped")
                continue
            print(f"-> pose {i}")
            if path_collision(rr.getActualQ(), start_q, table_z) or path_collision(start_q, q, table_z):
                raise SystemExit("Collision check failed right before moving. ABORTED.")
            if not rc.moveJ(start_q, args.speed, args.acc) or not rc.moveJ(q, args.speed, args.acc):
                raise SystemExit("Motion failed (protective stop / collision?). ABORTED. Check the robot.")
            time.sleep(1.0)
            measure(f"pose {i}")
        print("Back to start pose")
        if not rc.moveJ(start_q, args.speed, args.acc):
            raise SystemExit("Return to start failed.")
    except KeyboardInterrupt:
        print("\nCancelled.")
        if rc is not None:
            rc.stopJ(1.0)
    finally:
        if results:
            px = np.array([r["reproj_mean_px"] for r in results])
            mm = np.array([r["centre_err_mm"] for r in results])
            dg = np.array([r["rot_err_deg"] for r in results])
            summary = {"n_poses": len(results),
                       "reproj_mean_px": float(px.mean()), "reproj_worst_pose_px": float(px.max()),
                       "centre_err_mean_mm": float(mm.mean()), "centre_err_max_mm": float(mm.max()),
                       "rot_err_mean_deg": float(dg.mean()), "rot_err_max_deg": float(dg.max()),
                       "board_in_base_mm": [round(float(v) * 1000, 2) for v in T_base_board[:3, 3]],
                       "handeye_file": args.handeye, "poses": results}
            yaml.safe_dump(summary, open(os.path.join(args.out, "validation.yaml"), "w"), sort_keys=False)
            print(f"\nVALIDATION on {len(results)} poses: reprojection {px.mean():.2f} px mean "
                  f"(worst pose {px.max():.2f}), board centre {mm.mean():.1f} mm mean (max {mm.max():.1f}), "
                  f"rotation {dg.mean():.2f} deg mean")
            print(f"Saved {args.out}/validation.yaml + images (green = detected, red = predicted)")
        if rc is not None:
            rc.stopScript()
        ex.shutdown()
        cam.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
    os._exit(0)
