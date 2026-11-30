#!/usr/bin/env python3
"""
test_ur3e_vision.py
===================
Suite de Tests Unitaires et d'Intégration Automatisée
pour le Sous-Système de Computer Vision RealSense D435 & UR3e :
  1. Modèle d'intrinsèques caméra & projection 2D/3D (bijection pixel <-> métrique).
  2. Détection & Pose 6D solvePnP de la mire ArUco #582 (calibration Hand-Eye).
  3. Détection des Formes Géométriques 2D (Cercle, Triangle, Carré, Rectangle),
     centroïdes (u, v), dimensions (mm), orientation θ et couleur HSV.
  4. Suivi de main MediaPipe (21 landmarks, centre paume, roulis STOP 0° et gestes).
  5. Pipeline complet VisionEngine, superposition HUD et sérialisation JSON.
  6. Intégration dans UR3e Robot Studio.

Auteurs : AIR Robotics — UR3e Team
"""

import os
import sys
import math
import json
import unittest
import numpy as np
import cv2

# Import des modules ROS 2 modulaires (ur3e_bringup, ur3e_velocity, calibration, perception, servoing)
SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
ROS2_SRC_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
for _pkg in ("ur3e_bringup", "ur3e_velocity", "calibration", "perception", "servoing", "pymoveit2"):
    _pkg_path = os.path.join(ROS2_SRC_DIR, _pkg)
    if os.path.isdir(_pkg_path) and _pkg_path not in sys.path:
        sys.path.insert(0, _pkg_path)

from perception.ur3e_vision_pipeline import (
    CameraIntrinsics,
    HandTrackingResult,
    GeometricShapeDetector,
    ArucoCalibrationDetector,
    HandTrackingDetector,
    SyntheticVisionScene,
    VisionEngine,
    VisionOverlayRenderer,
    LabelStr,
    AdaptiveAngleSmoother,
    UsbCameraThread,
)
from servoing.ur3e_hand_servo import (
    UR3eHandVisualServoController,
)
from ur3e_velocity.ur3e_kinematics import (
    UR3E_JOINT_NAMES,
    compute_ur3e_fk,
    compute_ur3e_image_jacobian,
)


class TestCameraIntrinsics(unittest.TestCase):
    """Vérification du modèle d'intrinsèques et des conversions 2D/3D."""

    def setUp(self):
        self.intrinsics = CameraIntrinsics.default_realsense_d435(640, 480)

    def test_intrinsics_defaults(self):
        self.assertAlmostEqual(self.intrinsics.fx, 615.0)
        self.assertAlmostEqual(self.intrinsics.fy, 615.0)
        self.assertAlmostEqual(self.intrinsics.cx, 320.0)
        self.assertAlmostEqual(self.intrinsics.cy, 240.0)
        self.assertEqual(self.intrinsics.K.shape, (3, 3))

    def test_resolution_scaling(self):
        scaled = CameraIntrinsics.default_realsense_d435(1280, 720)
        self.assertAlmostEqual(scaled.fx, 615.0 * (1280 / 640))
        self.assertAlmostEqual(scaled.fy, 615.0 * (720 / 480))
        self.assertAlmostEqual(scaled.cx, 640.0)
        self.assertAlmostEqual(scaled.cy, 360.0)

    def test_pixel_to_3d_and_backprojection(self):
        # Point test : pixel (400, 300) à Z = 0.50 m
        u_orig, v_orig = 400.0, 300.0
        z_depth = 0.50

        x_m, y_m, z_m = self.intrinsics.pixel_to_3d(u_orig, v_orig, z_depth)
        self.assertEqual(z_m, z_depth)

        # Reprojection dans l'image
        u_proj, v_proj = self.intrinsics.project_3d_to_pixel(x_m, y_m, z_m)
        self.assertAlmostEqual(u_proj, int(u_orig), delta=1)
        self.assertAlmostEqual(v_proj, int(v_orig), delta=1)

    def test_optical_center_ray(self):
        # Le centre optique (320, 240) doit donner un vecteur le long de l'axe Z (0, 0, 1)
        ray = self.intrinsics.pixel_to_ray(320.0, 240.0)
        self.assertAlmostEqual(ray[0], 0.0, places=5)
        self.assertAlmostEqual(ray[1], 0.0, places=5)
        self.assertAlmostEqual(ray[2], 1.0, places=5)


class TestArucoCalibration(unittest.TestCase):
    """Vérification de la détection et pose 6D de mire ArUco."""

    def setUp(self):
        self.intrinsics = CameraIntrinsics.default_realsense_d435(640, 480)
        self.detector = ArucoCalibrationDetector(dict_id=cv2.aruco.DICT_5X5_1000, marker_size_m=0.100)

    def test_aruco_582_detection_and_pnp(self):
        # Création d'une image avec le marqueur #582
        img = np.full((480, 640, 3), 40, dtype=np.uint8)
        marker_size_px = 120
        marker_raw = cv2.aruco.generateImageMarker(self.detector.aruco_dict, 582, marker_size_px)
        marker_pad = cv2.copyMakeBorder(marker_raw, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        marker_bgr = cv2.cvtColor(marker_pad, cv2.COLOR_GRAY2BGR)

        mw, mh = marker_bgr.shape[1], marker_bgr.shape[0]
        tx, ty = 220, 150
        img[ty:ty + mh, tx:tx + mw] = marker_bgr

        results = self.detector.detect(img, self.intrinsics)
        self.assertEqual(len(results), 1, "Le marqueur #582 doit être détecté.")
        a = results[0]
        self.assertEqual(a.marker_id, 582)

        # Vérification du centroïde
        expected_cx = tx + mw // 2
        expected_cy = ty + mh // 2
        self.assertAlmostEqual(a.center_px[0], expected_cx, delta=4)
        self.assertAlmostEqual(a.center_px[1], expected_cy, delta=4)

        # Vérification de la distance 3D
        self.assertGreater(a.distance_m, 0.20)
        self.assertLess(a.distance_m, 1.50)
        self.assertGreater(a.tvec_m[2], 0.20)

        # Vérification des projections des axes 3D
        self.assertIn("origin", a.axis_endpoints_px)
        self.assertIn("x_axis", a.axis_endpoints_px)
        self.assertIn("y_axis", a.axis_endpoints_px)
        self.assertIn("z_axis", a.axis_endpoints_px)

        # Sérialisation JSON
        d = a.to_dict()
        self.assertEqual(d["marker_id"], 582)
        self.assertIn("translation_cm", d)
        self.assertIn("rpy_deg", d)

    def test_aruco_dictionary_switching(self):
        # Changer de dictionnaire vers DICT_4X4_50
        self.detector.set_dictionary(cv2.aruco.DICT_4X4_50)
        self.assertEqual(self.detector.dict_id, cv2.aruco.DICT_4X4_50)

        img = np.full((480, 640, 3), 40, dtype=np.uint8)
        marker_raw = cv2.aruco.generateImageMarker(self.detector.aruco_dict, 12, 120)
        marker_pad = cv2.copyMakeBorder(marker_raw, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        marker_bgr = cv2.cvtColor(marker_pad, cv2.COLOR_GRAY2BGR)
        mw, mh = marker_bgr.shape[1], marker_bgr.shape[0]
        img[150:150 + mh, 220:220 + mw] = marker_bgr

        res = self.detector.detect(img, self.intrinsics)
        self.assertEqual(len(res), 1)
        self.assertEqual(res[0].marker_id, 12)


class TestGeometricShapeDetector(unittest.TestCase):
    """Vérification de la détection et classification de formes géométriques."""

    def setUp(self):
        self.intrinsics = CameraIntrinsics.default_realsense_d435(640, 480)
        self.detector = GeometricShapeDetector(min_area=300.0, max_area_ratio=0.35)

    def test_detect_blue_circle(self):
        img = np.full((480, 640, 3), 30, dtype=np.uint8)
        cx, cy, r = 320, 240, 40
        cv2.circle(img, (cx, cy), r, (240, 120, 30), -1)  # Bleu BGR
        cv2.circle(img, (cx, cy), r, (180, 80, 10), 2)

        results = self.detector.detect(img, self.intrinsics, table_z_m=0.50)
        self.assertGreaterEqual(len(results), 1)
        c = results[0]
        self.assertEqual(c.shape_type, "Cercle")
        self.assertEqual(c.color_name, "Bleu")
        self.assertAlmostEqual(c.center_px[0], cx, delta=3)
        self.assertAlmostEqual(c.center_px[1], cy, delta=3)
        self.assertGreater(c.circularity, 0.70)

    def test_detect_yellow_square(self):
        img = np.full((480, 640, 3), 30, dtype=np.uint8)
        cx, cy, side = 260, 220, 60
        rect = ((cx, cy), (side, side), 0.0)
        box = cv2.boxPoints(rect).astype(np.int32)
        cv2.drawContours(img, [box], -1, (30, 225, 255), -1)  # Jaune BGR
        cv2.drawContours(img, [box], -1, (20, 180, 210), 2)

        results = self.detector.detect(img, self.intrinsics, table_z_m=0.50)
        self.assertGreaterEqual(len(results), 1)
        sq = results[0]
        self.assertEqual(sq.shape_type, "Carre")
        self.assertEqual(sq.color_name, "Jaune")
        self.assertAlmostEqual(sq.center_px[0], cx, delta=3)
        self.assertAlmostEqual(sq.center_px[1], cy, delta=3)

    def test_detect_red_triangle(self):
        img = np.full((480, 640, 3), 30, dtype=np.uint8)
        cx, cy, r = 350, 230, 45
        pts_tri = np.array([
            [cx, cy - r],
            [int(cx - r * 0.866), int(cy + r * 0.5)],
            [int(cx + r * 0.866), int(cy + r * 0.5)]
        ], dtype=np.int32)
        cv2.drawContours(img, [pts_tri], -1, (40, 40, 235), -1)  # Rouge BGR
        cv2.drawContours(img, [pts_tri], -1, (10, 10, 180), 2)

        results = self.detector.detect(img, self.intrinsics, table_z_m=0.50)
        self.assertGreaterEqual(len(results), 1)
        tri = results[0]
        self.assertEqual(tri.shape_type, "Triangle")
        self.assertEqual(tri.color_name, "Rouge")
        self.assertAlmostEqual(tri.center_px[0], cx, delta=4)
        self.assertAlmostEqual(tri.center_px[1], cy, delta=6)

    def test_detect_green_hexagon(self):
        img = np.full((480, 640, 3), 30, dtype=np.uint8)
        cx, cy, r = 320, 240, 50
        pts_hex = []
        for i in range(6):
            angle = i * (2.0 * math.pi / 6.0)
            px = int(round(cx + r * math.cos(angle)))
            py = int(round(cy + r * math.sin(angle)))
            pts_hex.append([px, py])
        pts_hex = np.array([pts_hex], dtype=np.int32)
        cv2.drawContours(img, pts_hex, -1, (45, 215, 55), -1)  # Vert BGR
        cv2.drawContours(img, pts_hex, -1, (30, 160, 40), 2)

        results = self.detector.detect(img, self.intrinsics, table_z_m=0.50)
        self.assertGreaterEqual(len(results), 1)
        h = results[0]
        self.assertEqual(h.shape_type, "Hexagone", "Un hexagone régulier ne doit pas être classifié comme un Cercle.")
        self.assertEqual(h.color_name, "Vert")

    def test_detect_magenta_ellipse(self):
        img = np.full((480, 640, 3), 30, dtype=np.uint8)
        cx, cy = 300, 200
        cv2.ellipse(img, (cx, cy), (65, 30), 25.0, 0, 360, (200, 50, 180), -1)  # Violet BGR
        cv2.ellipse(img, (cx, cy), (65, 30), 25.0, 0, 360, (160, 30, 140), 2)

        results = self.detector.detect(img, self.intrinsics, table_z_m=0.50)
        self.assertGreaterEqual(len(results), 1)
        ell = results[0]
        self.assertEqual(ell.shape_type, "Ellipse")

    def test_circular_hue_red_classification(self):
        # Création d'un patch HSV où la moitié des pixels a H=2 et l'autre moitié H=178
        hsv_test = np.zeros((100, 100, 3), dtype=np.uint8)
        hsv_test[:, :50, :] = [2, 200, 200]
        hsv_test[:, 50:, :] = [178, 200, 200]
        cnt = np.array([[[10, 10]], [[90, 10]], [[90, 90]], [[10, 90]]], dtype=np.int32)
        color_name, _ = self.detector._classify_color(hsv_test, cnt, 10, 10, 80, 80)
        self.assertEqual(color_name, "Rouge", "La moyenne circulaire doit classer H=[2, 178] comme Rouge et non Cyan.")


class TestHandTracking(unittest.TestCase):
    """Vérification de l'extraction de pose de main et de l'inclinaison."""

    def setUp(self):
        self.intrinsics = CameraIntrinsics.default_realsense_d435(640, 480)
        self.detector = HandTrackingDetector()
        self.scene = SyntheticVisionScene()

    def test_synthetic_hand_tracking(self):
        _, lms = self.scene.generate_frame(640, 480)
        dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)
        res = self.detector.detect(dummy_img, self.intrinsics, synthetic_landmarks=lms)

        self.assertIsNotNone(res)
        self.assertTrue(res.detected)
        self.assertEqual(len(res.landmarks_px), 21)
        self.assertEqual(res.gesture, "STOP (Paume Ouverte)")

        # L'angle de roulis doit être cohérent avec une posture STOP proche de la verticale
        self.assertLess(abs(res.roll_deg), 45.0)

        # Normale 3D de la paume normalisée
        norm = np.linalg.norm(res.normal_3d)
        self.assertAlmostEqual(norm, 1.0, delta=0.01)

        # Sérialisation
        d = res.to_dict()
        self.assertTrue(d["detected"])
        self.assertIn("roll_deg", d)
        self.assertIn("palm_3d_cm", d)

    def test_hand_metric_3d_landmarks(self):
        _, lms = self.scene.generate_frame(640, 480)
        dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)
        res = self.detector.detect(dummy_img, self.intrinsics, synthetic_landmarks=lms)
        self.assertIsNotNone(res)
        self.assertEqual(len(res.landmarks_3d_metric), 21)
        for lx, ly, lz in res.landmarks_3d_metric:
            self.assertGreater(lz, 0.20)
            self.assertLess(lz, 1.50)
        d = res.to_dict()
        self.assertIn("landmarks_3d_metric", d)
        self.assertEqual(len(d["landmarks_3d_metric"]), 21)
        self.assertEqual(res.handedness, "Right")

    def test_handedness_flip_and_mirror(self):
        _, lms = self.scene.generate_frame(640, 480)
        dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)

        # Default: physical Right hand
        res_default = self.detector.detect(dummy_img, self.intrinsics, synthetic_landmarks=lms)
        self.assertEqual(res_default.handedness, "Right")

        # Inversion forced True
        res_flipped = self.detector.detect(dummy_img, self.intrinsics, synthetic_landmarks=lms, flip_handedness=True)
        self.assertEqual(res_flipped.handedness, "Left")

        # Inversion forced False
        res_not_flipped = self.detector.detect(dummy_img, self.intrinsics, synthetic_landmarks=lms, flip_handedness=False)
        self.assertEqual(res_not_flipped.handedness, "Right")


class TestVisionEngineIntegration(unittest.TestCase):
    """Vérification de l'orchestration globale de la vision."""

    def setUp(self):
        self.engine = VisionEngine(
            marker_size_m=0.100,
            aruco_dict_id=cv2.aruco.DICT_5X5_1000,
            enable_shapes=True,
            enable_aruco=True,
            enable_hand=True,
            table_z_m=0.450
        )

    def test_full_pipeline_synthetic_scene(self):
        frame, lms = self.engine.generate_synthetic_frame(640, 480)
        res = self.engine.process_frame(frame, lms)

        self.assertEqual(res.frame_bgr.shape, (480, 640, 3))
        self.assertEqual(res.annotated_bgr.shape, (480, 640, 3))

        # ArUco #582 doit être détecté
        self.assertGreaterEqual(len(res.arucos), 1)
        self.assertEqual(res.arucos[0].marker_id, 582)

        # Les formes doivent être détectées
        self.assertGreaterEqual(len(res.shapes), 3)
        detected_types = {s.shape_type for s in res.shapes}
        self.assertTrue("Cercle" in detected_types or "Carre" in detected_types or "Triangle" in detected_types)

        # La main doit être détectée
        self.assertIsNotNone(res.hand)
        self.assertTrue(res.hand.detected)

        # Validation de la structure JSON de télémétrie complète
        meta = res.to_dict()
        json_str = json.dumps(meta, indent=2)
        self.assertGreater(len(json_str), 100)
        self.assertIn("shapes", meta)
        self.assertIn("arucos", meta)
        self.assertIn("hand", meta)

    def test_vision_engine_mirror_mode(self):
        # Image with distinct left and right colors
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        img[:, :320] = (255, 0, 0)  # Left half Blue
        img[:, 320:] = (0, 0, 255)  # Right half Red

        # Mirror mode ON
        engine_mirror = VisionEngine(mirror_mode=True)
        res_mirror = engine_mirror.process_frame(img)
        # When mirrored horizontally, left becomes Red and right becomes Blue
        self.assertEqual(tuple(res_mirror.frame_bgr[240, 100]), (0, 0, 255))
        self.assertEqual(tuple(res_mirror.frame_bgr[240, 540]), (255, 0, 0))

        # Mirror mode OFF
        engine_normal = VisionEngine(mirror_mode=False)
        res_normal = engine_normal.process_frame(img)
        self.assertEqual(tuple(res_normal.frame_bgr[240, 100]), (255, 0, 0))
        self.assertEqual(tuple(res_normal.frame_bgr[240, 540]), (0, 0, 255))

    def test_aruco_in_mirror_mode(self):
        engine_normal = VisionEngine(mirror_mode=False, enable_shapes=False, enable_hand=False, enable_aruco=True)
        frame_synth, _ = engine_normal.generate_synthetic_frame(640, 480)
        res_normal = engine_normal.process_frame(frame_synth)
        self.assertGreater(len(res_normal.arucos), 0)
        orig_cx = res_normal.arucos[0].center_px[0]

        engine_mirror = VisionEngine(mirror_mode=True, enable_shapes=False, enable_hand=False, enable_aruco=True)
        res_mirror = engine_mirror.process_frame(frame_synth)
        self.assertGreater(len(res_mirror.arucos), 0)
        mirrored_cx = res_mirror.arucos[0].center_px[0]
        # Mirrored horizontal coordinate must equal w - 1 - orig_cx
        self.assertAlmostEqual(mirrored_cx, 640 - 1 - orig_cx, delta=3.0)


class TestVisionEdgeCases(unittest.TestCase):
    """Vérification explicite des cas limites et robustesse aux anomalies."""

    def setUp(self):
        self.engine = VisionEngine()

    def test_empty_black_frame(self):
        black_img = np.zeros((480, 640, 3), dtype=np.uint8)
        res = self.engine.process_frame(black_img)
        self.assertEqual(len(res.shapes), 0)
        self.assertEqual(len(res.arucos), 0)
        self.assertIsNone(res.hand)
        self.assertIsNotNone(res.warning_msg)
        self.assertIn("SOMBRE/NOIRE", res.warning_msg)
        self.assertEqual(res.annotated_bgr.shape, (480, 640, 3))

    def test_no_hand_hallucination_on_real_inputs(self):
        # Image réelle avec motif quelconque mais sans main
        img = np.full((480, 640, 3), 120, dtype=np.uint8)
        cv2.rectangle(img, (100, 100), (300, 300), (80, 140, 90), -1)
        res = self.engine.process_frame(img, synthetic_landmarks=None)
        # Aucune main ne doit être hallucinée
        self.assertIsNone(res.hand)

    def test_standby_frame_generation(self):
        standby = self.engine.generate_standby_frame(640, 480, "En attente flux ROS 2", "RealSense D435")
        self.assertEqual(standby.shape, (480, 640, 3))
        res = self.engine.process_frame(standby, synthetic_landmarks=None)
        self.assertIsNone(res.hand)

    def test_uniform_white_frame(self):
        white_img = np.full((480, 640, 3), 255, dtype=np.uint8)
        res = self.engine.process_frame(white_img)
        self.assertEqual(len(res.shapes), 0)
        self.assertEqual(len(res.arucos), 0)
        self.assertEqual(res.annotated_bgr.shape, (480, 640, 3))

    def test_random_noise_frame(self):
        np.random.seed(42)
        noise_img = np.random.randint(0, 256, (480, 640, 3), dtype=np.uint8)
        res = self.engine.process_frame(noise_img)
        self.assertEqual(res.annotated_bgr.shape, (480, 640, 3))
        # Doit s'exécuter sans exception
        self.assertIsInstance(res.shapes, list)
        self.assertIsInstance(res.arucos, list)

    def test_dynamic_resolution_change(self):
        # 1280x720 HD
        frame_hd = np.zeros((720, 1280, 3), dtype=np.uint8)
        res_hd = self.engine.process_frame(frame_hd)
        self.assertEqual(res_hd.annotated_bgr.shape, (720, 1280, 3))
        self.assertEqual(self.engine.intrinsics.width, 1280)
        self.assertEqual(self.engine.intrinsics.height, 720)

        # 320x240 QVGA
        frame_qvga = np.zeros((240, 320, 3), dtype=np.uint8)
        res_qvga = self.engine.process_frame(frame_qvga)
        self.assertEqual(res_qvga.annotated_bgr.shape, (240, 320, 3))
        self.assertEqual(self.engine.intrinsics.width, 320)
        self.assertEqual(self.engine.intrinsics.height, 240)

    def test_json_strict_serializability(self):
        frame, lms = self.engine.generate_synthetic_frame(640, 480)
        res = self.engine.process_frame(frame, lms)
        meta = res.to_dict()

        # Ne doit lever aucun TypeError (pas de np.float64, np.ndarray direct)
        serialized = json.dumps(meta)
        deserialized = json.loads(serialized)
        self.assertIn("timestamp", deserialized)
        self.assertIn("shapes", deserialized)
        self.assertIn("arucos", deserialized)

    def test_usb_camera_thread_lifecycle(self):
        # UsbCameraThread with an invalid device index should start, report 0 fps, not crash, and stop cleanly
        thread = UsbCameraThread(dev_indices=[999])
        thread.start()
        import time
        time.sleep(0.05)
        frame = thread.get_frame()
        self.assertTrue(frame is None or isinstance(frame, np.ndarray))
        thread.stop()
        thread.join(timeout=1.0)
        self.assertFalse(thread.is_alive())


class TestLabelStrAndSmoothing(unittest.TestCase):
    """Vérification de la compatibilité bilingue de LabelStr et du filtre adaptatif."""

    def test_translatable_label_str(self):
        s = LabelStr("Circle", "Cercle")
        # Doit matcher à la fois le libellé anglais et français
        self.assertEqual(s, "Circle")
        self.assertEqual(s, "Cercle")
        self.assertTrue(s == "Circle")
        self.assertTrue(s == "Cercle")
        # L'affichage par défaut doit être en anglais
        self.assertEqual(str(s), "Circle")
        self.assertEqual(f"{s}", "Circle")
        # Clé de hachage cohérente
        h1 = hash(s)
        h2 = hash(LabelStr("Circle", "Cercle"))
        self.assertEqual(h1, h2)

    def test_adaptive_angle_smoother(self):
        smoother = AdaptiveAngleSmoother(alpha_slow=0.30, alpha_fast=0.85, vel_thresh=4.0)
        # Initialisation sur première valeur
        v0 = smoother.filter(10.0)
        self.assertEqual(v0, 10.0)

        # Petite variation (bruit haute fréquence, jitter < vel_thresh)
        v1 = smoother.filter(10.5)
        # Doit être fortement amorti (alpha proche de alpha_slow = 0.3)
        self.assertLess(v1, 10.5)
        self.assertGreater(v1, 10.0)

        # Grande variation soudaine (mouvement intentionnel rapide >> vel_thresh)
        v_jump = smoother.filter(50.0)
        # Doit suivre rapidement avec alpha proche de alpha_fast = 0.85
        self.assertGreater(v_jump, 40.0)

        # Reset
        smoother.reset()
        self.assertIsNone(smoother.val)


class TestUR3eHandVisualServoing(unittest.TestCase):
    """
    Validation unitaire et dynamique du contrôleur d'asservissement visuel Eye-in-Hand :
      - Pivotement direct coordonné de l'épaule (J2) et du coude (J3) sur inclinaison de la main.
      - Modes de répartition d'effort (50/50, 70/30, 30/70, épaule seule, coude seul, jacobienne DLS).
      - Suivi horizontal de la base (J1 / shoulder_pan_joint).
      - Zone morte continue douce (C0 soft-deadband).
      - Clamping strict de la vitesse articulaire (bornes 5-25 deg/s, défaut 18 deg/s).
      - Limitation de l'accélération articulaire sans à-coups (a_max * dt).
      - Chien de garde (Watchdog) : décélération douce vers zéro et maintien de position sur perte de main (> 0.25s).
      - Butées logicielles physiques strictes anti-collision.
      - Arrêt d'urgence logiciel (E-Stop).
      - Inversion des sens articulaires (Pan, Épaule, Coude, Roulis).
      - Sélection des sources d'inclinaison (tangage seul, roulis seul, composite).
    """

    def _make_hand(
        self,
        detected: bool = True,
        pan_deg: float = 0.0,
        tilt_deg: float = 0.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        incline_deg: float = 0.0
    ) -> HandTrackingResult:
        return HandTrackingResult(
            detected=detected,
            palm_center_px=(320, 240),
            palm_3d_m=(0.0, 0.0, 0.45),
            palm_3d_cm=(0.0, 0.0, 45.0),
            landmarks_px=[(320, 240)] * 21,
            landmarks_3d=[(0.0, 0.0, 0.0)] * 21,
            roll_deg=roll_deg,
            pan_deg=pan_deg,
            tilt_deg=tilt_deg,
            normal_3d=np.array([0.0, 0.0, -1.0]),
            gesture="STOP (Paume Ouverte)",
            pitch_deg=pitch_deg,
            incline_deg=incline_deg
        )

    def test_hand_inclination_to_shoulder_and_elbow_50_50(self):
        controller = UR3eHandVisualServoController(
            mapping_mode="shoulder_elbow_50_50",
            incline_source="tilt_only",
            deadband_deg=3.5,
            gain=1.0,
            max_joint_speed_deg_s=18.0,
            max_joint_accel_deg_s2=60.0
        )
        controller.alpha_smooth = 1.0

        hand = self._make_hand(detected=True, tilt_deg=10.0, pan_deg=0.0, roll_deg=0.0)
        q = [0.0] * 6
        t = 1.0
        for _ in range(10):
            res = controller.step(hand, q, now=t, dt=0.05)
            q = res.target_joints_rad
            t += 0.05

        self.assertEqual(res.status, "TRACKING_ACTIVE")
        self.assertTrue(res.hand_detected)
        v_sh = res.joint_velocities_rad_s[1]
        v_elb = res.joint_velocities_rad_s[2]
        self.assertGreater(v_sh, 0.0)
        self.assertGreater(v_elb, 0.0)
        self.assertAlmostEqual(v_sh, v_elb, places=5)

        self.assertGreater(res.target_joints_deg[1], 0.0)
        self.assertAlmostEqual(res.target_joints_deg[1], res.target_joints_deg[2], places=4)

        v_wrist = res.joint_velocities_rad_s[3]
        self.assertAlmostEqual(v_wrist, -0.35 * (v_sh + v_elb), places=5)

    def test_mapping_modes(self):
        hand = self._make_hand(detected=True, tilt_deg=8.0)

        # 1. Épaule seule (shoulder_only)
        c_sh = UR3eHandVisualServoController(mapping_mode="shoulder_only", incline_source="tilt_only")
        c_sh.alpha_smooth = 1.0
        q = [0.0] * 6
        t = 1.0
        for _ in range(10):
            res_sh = c_sh.step(hand, q, now=t, dt=0.05)
            q = res_sh.target_joints_rad
            t += 0.05
        self.assertGreater(res_sh.joint_velocities_rad_s[1], 0.0)
        self.assertEqual(res_sh.joint_velocities_rad_s[2], 0.0)

        # 2. Coude seul (elbow_only)
        c_elb = UR3eHandVisualServoController(mapping_mode="elbow_only", incline_source="tilt_only")
        c_elb.alpha_smooth = 1.0
        q = [0.0] * 6
        t = 1.0
        for _ in range(10):
            res_elb = c_elb.step(hand, q, now=t, dt=0.05)
            q = res_elb.target_joints_rad
            t += 0.05
        self.assertEqual(res_elb.joint_velocities_rad_s[1], 0.0)
        self.assertGreater(res_elb.joint_velocities_rad_s[2], 0.0)

        # 3. 70/30 (Priorité épaule)
        c_70_30 = UR3eHandVisualServoController(mapping_mode="shoulder_elbow_70_30", incline_source="tilt_only")
        c_70_30.alpha_smooth = 1.0
        q = [0.0] * 6
        t = 1.0
        for _ in range(10):
            res_70_30 = c_70_30.step(hand, q, now=t, dt=0.05)
            q = res_70_30.target_joints_rad
            t += 0.05
        self.assertGreater(res_70_30.joint_velocities_rad_s[1], res_70_30.joint_velocities_rad_s[2])
        ratio_70_30 = res_70_30.joint_velocities_rad_s[1] / res_70_30.joint_velocities_rad_s[2]
        self.assertAlmostEqual(ratio_70_30, 0.70 / 0.30, places=4)

        # 4. 30/70 (Priorité coude)
        c_30_70 = UR3eHandVisualServoController(mapping_mode="shoulder_elbow_30_70", incline_source="tilt_only")
        c_30_70.alpha_smooth = 1.0
        q = [0.0] * 6
        t = 1.0
        for _ in range(10):
            res_30_70 = c_30_70.step(hand, q, now=t, dt=0.05)
            q = res_30_70.target_joints_rad
            t += 0.05
        self.assertGreater(res_30_70.joint_velocities_rad_s[2], res_30_70.joint_velocities_rad_s[1])
        ratio_30_70 = res_30_70.joint_velocities_rad_s[1] / res_30_70.joint_velocities_rad_s[2]
        self.assertAlmostEqual(ratio_30_70, 0.30 / 0.70, places=4)

    def test_base_pan_horizontal_tracking(self):
        controller = UR3eHandVisualServoController(deadband_deg=3.5)
        controller.alpha_smooth = 1.0

        hand_pos = self._make_hand(detected=True, pan_deg=15.0, tilt_deg=0.0, roll_deg=0.0)
        res_pos = controller.step(hand_pos, [0.0]*6, now=1.0, dt=0.05)
        self.assertGreater(res_pos.joint_velocities_rad_s[0], 0.0)
        self.assertEqual(res_pos.joint_velocities_rad_s[1], 0.0)
        self.assertEqual(res_pos.joint_velocities_rad_s[2], 0.0)

        controller.reset()
        controller.alpha_smooth = 1.0
        hand_neg = self._make_hand(detected=True, pan_deg=-15.0, tilt_deg=0.0, roll_deg=0.0)
        res_neg = controller.step(hand_neg, [0.0]*6, now=1.0, dt=0.05)
        self.assertLess(res_neg.joint_velocities_rad_s[0], 0.0)

    def test_deadband_filtering(self):
        controller = UR3eHandVisualServoController(deadband_deg=3.5)
        controller.alpha_smooth = 1.0

        hand_inside = self._make_hand(detected=True, pan_deg=2.1, tilt_deg=-1.8, roll_deg=2.0)
        res = controller.step(hand_inside, [0.0]*6, now=1.0, dt=0.05)

        self.assertEqual(res.status, "ALIGNED")
        for v in res.joint_velocities_rad_s:
            self.assertEqual(v, 0.0)

        self.assertEqual(UR3eHandVisualServoController.soft_deadband(2.0, 3.5), 0.0)
        self.assertEqual(UR3eHandVisualServoController.soft_deadband(-3.0, 3.5), 0.0)
        self.assertEqual(UR3eHandVisualServoController.soft_deadband(3.5, 3.5), 0.0)
        self.assertAlmostEqual(UR3eHandVisualServoController.soft_deadband(5.5, 3.5), 2.0)
        self.assertAlmostEqual(UR3eHandVisualServoController.soft_deadband(-6.0, 3.5), -2.5)

    def test_velocity_clamping(self):
        controller = UR3eHandVisualServoController(
            max_joint_speed_deg_s=16.0,
            max_joint_accel_deg_s2=60.0
        )
        controller.alpha_smooth = 1.0

        hand_extreme = self._make_hand(detected=True, pan_deg=80.0, tilt_deg=80.0, roll_deg=80.0)

        q = [0.0] * 6
        t = 1.0
        for _ in range(20):
            res = controller.step(hand_extreme, q, now=t, dt=0.05)
            q = res.target_joints_rad
            t += 0.05

        for i, spd in enumerate(res.joint_speeds_deg_s):
            self.assertLessEqual(abs(spd), 16.0001, f"Joint {i} speed {spd} exceeded clamped max 16.0 deg/s")

    def test_acceleration_limiting(self):
        controller = UR3eHandVisualServoController(
            max_joint_speed_deg_s=25.0,
            max_joint_accel_deg_s2=20.0
        )
        controller.alpha_smooth = 1.0

        hand_huge = self._make_hand(detected=True, pan_deg=60.0, tilt_deg=60.0)
        dt = 0.05
        res_step1 = controller.step(hand_huge, [0.0]*6, now=1.0, dt=dt)

        max_allowed_delta = 20.0 * dt + 1e-4
        for i, spd in enumerate(res_step1.joint_speeds_deg_s):
            self.assertLessEqual(abs(spd), max_allowed_delta, f"Joint {i} exceeded acceleration ramp on step 1: {spd}")

    def test_safety_watchdog_hand_lost(self):
        controller = UR3eHandVisualServoController(
            watchdog_timeout_s=0.25,
            max_joint_accel_deg_s2=30.0
        )
        controller.alpha_smooth = 1.0

        hand = self._make_hand(detected=True, tilt_deg=20.0)
        res1 = controller.step(hand, [0.0]*6, now=1.0, dt=0.05)
        self.assertTrue(res1.hand_detected)
        self.assertEqual(res1.status, "TRACKING_ACTIVE")

        res_lost = controller.step(None, res1.target_joints_rad, now=1.40, dt=0.05)
        self.assertFalse(res_lost.hand_detected)
        self.assertEqual(res_lost.status, "WATCHDOG_HOLD")

        q = res_lost.target_joints_rad
        t = 1.45
        for _ in range(15):
            res_hold = controller.step(None, q, now=t, dt=0.05)
            q = res_hold.target_joints_rad
            t += 0.05

        self.assertEqual(res_hold.status, "WATCHDOG_HOLD")
        for v in res_hold.joint_velocities_rad_s:
            self.assertEqual(v, 0.0)

    def test_joint_limits_collision_protection(self):
        controller = UR3eHandVisualServoController(
            max_joint_speed_deg_s=25.0,
            max_joint_accel_deg_s2=60.0
        )
        controller.alpha_smooth = 1.0

        q_near_limit = [0.0, math.radians(169.8), 0.0, 0.0, 0.0, 0.0]
        hand_up = self._make_hand(detected=True, tilt_deg=30.0)

        res = controller.step(hand_up, q_near_limit, now=1.0, dt=0.10)
        self.assertLessEqual(res.target_joints_deg[1], 170.0001)
        self.assertEqual(res.status, "SAFETY_LIMIT")

    def test_emergency_stop(self):
        controller = UR3eHandVisualServoController()
        controller.alpha_smooth = 1.0

        hand = self._make_hand(detected=True, tilt_deg=20.0)
        res_active = controller.step(hand, [0.0]*6, now=1.0, dt=0.05)
        self.assertEqual(res_active.status, "TRACKING_ACTIVE")

        controller.emergency_stop()
        res_stopped = controller.step(hand, res_active.target_joints_rad, now=1.05, dt=0.05)
        self.assertEqual(res_stopped.status, "ESTOP")
        self.assertEqual(res_stopped.joint_velocities_rad_s, [0.0]*6)
        self.assertEqual(res_stopped.target_joints_rad, res_active.target_joints_rad)

        controller.reset_stop()
        res_resumed = controller.step(hand, res_active.target_joints_rad, now=1.10, dt=0.05)
        self.assertEqual(res_resumed.status, "TRACKING_ACTIVE")

    def test_axis_inversions(self):
        c_direct = UR3eHandVisualServoController()
        c_direct.alpha_smooth = 1.0
        hand = self._make_hand(detected=True, pan_deg=10.0, tilt_deg=10.0, roll_deg=10.0)

        res_dir = c_direct.step(hand, [0.0]*6, now=1.0, dt=0.05)

        c_inv = UR3eHandVisualServoController()
        c_inv.alpha_smooth = 1.0
        c_inv.invert_pan = True
        c_inv.invert_shoulder = True
        c_inv.invert_elbow = True
        c_inv.invert_roll = True

        res_inv = c_inv.step(hand, [0.0]*6, now=1.0, dt=0.05)

        self.assertAlmostEqual(res_inv.joint_velocities_rad_s[0], -res_dir.joint_velocities_rad_s[0], places=5)
        self.assertAlmostEqual(res_inv.joint_velocities_rad_s[1], -res_dir.joint_velocities_rad_s[1], places=5)
        self.assertAlmostEqual(res_inv.joint_velocities_rad_s[2], -res_dir.joint_velocities_rad_s[2], places=5)
        self.assertAlmostEqual(res_inv.joint_velocities_rad_s[5], -res_dir.joint_velocities_rad_s[5], places=5)

    def test_incline_sources(self):
        c_tilt = UR3eHandVisualServoController(incline_source="tilt_only")
        raw, eff = c_tilt.compute_incline_angle(tilt_deg=15.0, roll_deg=30.0)
        self.assertEqual(raw, 15.0)

        c_roll = UR3eHandVisualServoController(incline_source="roll_only")
        raw_r, eff_r = c_roll.compute_incline_angle(tilt_deg=15.0, roll_deg=30.0)
        self.assertEqual(raw_r, 30.0)

        c_both = UR3eHandVisualServoController(incline_source="tilt_and_roll")
        raw_b, eff_b = c_both.compute_incline_angle(tilt_deg=15.0, roll_deg=30.0)
        self.assertEqual(raw_b, 15.0 + 0.5 * 30.0)

    def test_jacobian_dls_mode(self):
        c_dls = UR3eHandVisualServoController(mapping_mode="jacobian_dls")
        c_dls.alpha_smooth = 1.0
        hand = self._make_hand(detected=True, tilt_deg=15.0, pan_deg=10.0, roll_deg=5.0)

        q_home = [0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0]
        res = c_dls.step(hand, q_home, now=1.0, dt=0.05)

        self.assertEqual(res.status, "TRACKING_ACTIVE")
        self.assertEqual(len(res.joint_velocities_rad_s), 6)
        for spd in res.joint_speeds_deg_s:
            self.assertLessEqual(abs(spd), 18.0001)

    def test_nan_and_inf_resilience(self):
        controller = UR3eHandVisualServoController()
        controller.alpha_smooth = 1.0
        # 1. NaN inputs
        h_nan = self._make_hand(detected=True, pan_deg=float("nan"), tilt_deg=float("nan"), roll_deg=float("nan"), pitch_deg=float("nan"))
        res_nan = controller.step(h_nan, [0.0]*6, now=1.0, dt=0.05)
        for v in res_nan.target_joints_rad:
            self.assertFalse(math.isnan(v), "Target joints should not contain NaN")
            self.assertTrue(math.isfinite(v), "Target joints must be finite")
        for v in res_nan.joint_velocities_rad_s:
            self.assertFalse(math.isnan(v), "Joint velocities should not contain NaN")
            self.assertTrue(math.isfinite(v), "Joint velocities must be finite")

        # 2. Inf inputs
        h_inf = self._make_hand(detected=True, pan_deg=float("inf"), tilt_deg=float("-inf"), roll_deg=float("inf"))
        res_inf = controller.step(h_inf, [0.0]*6, now=1.05, dt=0.05)
        for v in res_inf.target_joints_rad:
            self.assertTrue(math.isfinite(v), "Target joints must remain finite on Inf")

        # 3. Clean recovery on subsequent valid hand
        h_valid = self._make_hand(detected=True, tilt_deg=15.0)
        res_rec = controller.step(h_valid, [0.0]*6, now=1.10, dt=0.05)
        self.assertEqual(res_rec.status, "TRACKING_ACTIVE")
        self.assertGreater(res_rec.joint_velocities_rad_s[1], 0.0)

    def test_transient_hand_loss_watchdog(self):
        controller = UR3eHandVisualServoController(watchdog_timeout_s=0.25)
        controller.alpha_smooth = 1.0

        hand = self._make_hand(detected=True, tilt_deg=20.0)
        res1 = controller.step(hand, [0.0]*6, now=1.0, dt=0.05)
        self.assertTrue(res1.hand_detected)
        self.assertEqual(res1.status, "TRACKING_ACTIVE")

        # Hand lost immediately afterwards (delta t = 0.05 <= 0.25s)
        res_transient = controller.step(None, res1.target_joints_rad, now=1.05, dt=0.05)
        self.assertFalse(res_transient.hand_detected, "Must report hand_detected=False when hand is None")
        self.assertEqual(res_transient.status, "WATCHDOG_DECEL")
        self.assertLessEqual(res_transient.joint_velocities_rad_s[1], res1.joint_velocities_rad_s[1])

    def test_pitch_incline_source(self):
        # 1. Pitch only
        c_pitch = UR3eHandVisualServoController(incline_source="pitch_only")
        c_pitch.alpha_smooth = 1.0
        hand_pitch = self._make_hand(detected=True, pitch_deg=15.0, tilt_deg=0.0, roll_deg=0.0)
        res_pitch = c_pitch.step(hand_pitch, [0.0]*6, now=1.0, dt=0.05)
        self.assertGreater(res_pitch.joint_velocities_rad_s[1], 0.0)
        self.assertGreater(res_pitch.joint_velocities_rad_s[2], 0.0)

        # 2. Pitch and roll
        c_pr = UR3eHandVisualServoController(incline_source="pitch_and_roll")
        raw_pr, eff_pr = c_pr.compute_incline_angle(tilt_deg=0.0, roll_deg=20.0, pitch_deg=10.0)
        self.assertEqual(raw_pr, 10.0 + 0.5 * 20.0)

    def test_joint_limit_velocity_state(self):
        controller = UR3eHandVisualServoController(max_joint_speed_deg_s=25.0)
        controller.alpha_smooth = 1.0
        q_limit = [0.0, math.radians(170.0), 0.0, 0.0, 0.0, 0.0]
        hand_up = self._make_hand(detected=True, tilt_deg=25.0)

        res = controller.step(hand_up, q_limit, now=1.0, dt=0.05)
        self.assertEqual(res.status, "SAFETY_LIMIT")
        # dq_prev for J2 should be zeroed to prevent windup
        self.assertEqual(controller.dq_prev[1], 0.0)

    def test_invalid_joint_dimensions(self):
        controller = UR3eHandVisualServoController()
        hand = self._make_hand(detected=True, tilt_deg=10.0)
        # 4 joints instead of 6
        res4 = controller.step(hand, [0.0, 0.0, 0.0, 0.0], now=1.0, dt=0.05)
        self.assertEqual(len(res4.target_joints_rad), 6)
        # 8 joints instead of 6
        res8 = controller.step(hand, [0.0]*8, now=1.05, dt=0.05)
        self.assertEqual(len(res8.target_joints_rad), 6)

    def test_compute_ur3e_fk_linking(self):
        # 1. Zero posture
        pos0, rpy0 = compute_ur3e_fk([0.0]*6)
        self.assertEqual(len(pos0), 3)
        self.assertEqual(len(rpy0), 3)
        for v in pos0:
            self.assertTrue(math.isfinite(v))
        for v in rpy0:
            self.assertTrue(math.isfinite(v))

        # 2. Vertical posture (calibrée d'après config/my_ur3e_calibration.yaml : X ≈ +0.75 mm)
        pos_up, rpy_up = compute_ur3e_fk([0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0])
        self.assertAlmostEqual(pos_up[0], 0.000746, places=4)
        self.assertGreater(pos_up[2], 0.60)  # UR3e extended upwards ~0.69m

    def test_servo_hud_overlay_rendering(self):
        # Test HUD telemetry & grasp contour overlay generation (headless, no GUI dependency)
        from servoing.ur3e_gem4_assistant import ContourGraspPlan, draw_grasp_contour_overlay

        engine = VisionEngine(marker_size_m=0.050, aruco_dict_id=cv2.aruco.DICT_5X5_1000, enable_shapes=True, enable_aruco=True, enable_hand=False)
        scene, _ = SyntheticVisionScene(aruco_dict_id=cv2.aruco.DICT_5X5_1000).generate_frame(640, 480)
        res = engine.process_frame(scene)
        out_frame = VisionOverlayRenderer.render_overlay(
            np.zeros((480, 640, 3), dtype=np.uint8),
            shapes=res.shapes,
            arucos=res.arucos,
            hand=res.hand,
            intrinsics=engine.intrinsics,
            show_grid=True,
            show_hud_table=True,
        )
        plan = ContourGraspPlan(
            source="aruco",
            label="ArUco #582",
            marker_id=582,
            center_px=(320, 240),
            left_jaw_px=(270, 240),
            right_jaw_px=(370, 240),
            contour_pts=np.array([[270, 190], [370, 190], [370, 290], [270, 290]], dtype=np.float32),
            grasp_angle_deg=0.0,
            grasp_width_mm=50.0,
            pos_cam_m=(0.0, 0.0, 0.40),
            pos_base_m=(0.15, -0.22, 0.35),
        )
        out_frame = draw_grasp_contour_overlay(out_frame, plan)
        self.assertEqual(out_frame.shape, (480, 640, 3))
        self.assertGreater(np.count_nonzero(out_frame), 50000)

    def test_compute_ur3e_image_jacobian(self):
        """Vérifie le calcul et la forme de la Jacobienne d'interaction image."""
        q = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
        p_cam, R_cam, J, J_img = compute_ur3e_image_jacobian(q, z_dist_m=0.45, pan_rad=0.0, tilt_rad=0.0)
        self.assertEqual(p_cam.shape, (3,))
        self.assertEqual(R_cam.shape, (3, 3))
        self.assertEqual(J.shape, (6, 6))
        self.assertEqual(J_img.shape, (2, 6))
        for v in J_img.flatten():
            self.assertTrue(math.isfinite(v))

    def test_ego_motion_compensation_cancels_camera_movement(self):
        """Vérifie que le mouvement de la caméra ne provoque pas de recalcul perpétuel pour une main immobile."""
        controller = UR3eHandVisualServoController(
            mapping_mode="shoulder_elbow_50_50",
            incline_source="tilt_and_roll",
            deadband_deg=3.5,
            gain=1.15,
            max_joint_speed_deg_s=18.0,
            ego_motion_compensation=True,
            auto_center_camera=True
        )

        q_init = [math.radians(d) for d in [0.0, -75.0, 75.0, 0.0, 90.0, 0.0]]
        p_cam0, R_cam0, _, _ = compute_ur3e_image_jacobian(q_init, z_dist_m=0.45)
        # Position 3D de la main fixe dans le repère Base
        Z_hand = 0.45
        p_hand_base = p_cam0 + R_cam0 @ np.array([
            Z_hand * math.tan(math.radians(10.0)),
            Z_hand * math.tan(math.radians(8.0)),
            Z_hand
        ])

        q = list(q_init)
        t = 1.0
        # Simulation en boucle fermée : la caméra bouge et compense l'ego-motion
        for step in range(50):
            p_cam, R_cam, _, _ = compute_ur3e_image_jacobian(q, z_dist_m=0.45)
            p_hand_cam = R_cam.T @ (p_hand_base - p_cam)
            Z = max(0.15, p_hand_cam[2])
            raw_pan = math.degrees(math.atan2(p_hand_cam[0], Z))
            raw_tilt = math.degrees(math.atan2(p_hand_cam[1], Z))

            hand = self._make_hand(detected=True, pan_deg=raw_pan, tilt_deg=raw_tilt, roll_deg=0.0)
            res = controller.step(hand, q, now=t, dt=0.05, actual_joints_rad=q)
            q = res.target_joints_rad
            t += 0.05

        # La caméra s'est centrée et a stabilisé à zéro vitesse (ALIGNÉ, pas de recalcul perpétuel)
        self.assertTrue(res.camera_centered)
        self.assertLessEqual(abs(res.hand_pan_deg), 3.5)
        self.assertLessEqual(abs(res.hand_tilt_deg), 3.5)
        self.assertEqual(res.status, "ALIGNED")
        self.assertAlmostEqual(max(abs(s) for s in res.joint_speeds_deg_s), 0.0, places=2)

    def test_automatic_camera_centering_on_hand(self):
        """Vérifie le centrage optique automatique de la caméra sur la paume de la main."""
        controller = UR3eHandVisualServoController(
            mapping_mode="shoulder_elbow_50_50",
            incline_source="tilt_and_roll",
            deadband_deg=3.5,
            gain=1.2,
            max_joint_speed_deg_s=18.0,
            ego_motion_compensation=True,
            auto_center_camera=True
        )

        q_init = [math.radians(d) for d in [-0.2, -97.6, -27.4, -77.6, 89.2, -3.5]]
        p_cam0, R_cam0, _, _ = compute_ur3e_image_jacobian(q_init, z_dist_m=0.45)
        Z_hand = 0.45
        p_hand_base = p_cam0 + R_cam0 @ np.array([
            Z_hand * math.tan(math.radians(12.0)),
            Z_hand * math.tan(math.radians(10.0)),
            Z_hand
        ])

        q = list(q_init)
        t = 1.0
        for _ in range(60):
            p_cam, R_cam, _, _ = compute_ur3e_image_jacobian(q, z_dist_m=0.45)
            p_hand_cam = R_cam.T @ (p_hand_base - p_cam)
            Z = max(0.15, p_hand_cam[2])
            raw_pan = math.degrees(math.atan2(p_hand_cam[0], Z))
            raw_tilt = math.degrees(math.atan2(p_hand_cam[1], Z))

            hand = self._make_hand(detected=True, pan_deg=raw_pan, tilt_deg=raw_tilt, roll_deg=0.0)
            res = controller.step(hand, q, now=t, dt=0.05, actual_joints_rad=q)
            q = res.target_joints_rad
            t += 0.05

        self.assertTrue(controller.is_centered_lock)
        self.assertTrue(res.camera_centered)
        self.assertLess(abs(raw_pan), 1.2)
        self.assertLess(abs(raw_tilt), 1.2)

    def test_stillness_reference_adaptation(self):
        """Vérifie que l'inclinaison statique d'une main immobile adapte sa référence et stoppe."""
        controller = UR3eHandVisualServoController(
            mapping_mode="shoulder_elbow_50_50",
            incline_source="tilt_and_roll",
            deadband_deg=3.5,
            gain=1.15,
            ego_motion_compensation=True,
            auto_center_camera=True
        )
        q = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
        t = 1.0
        # Main immobile inclinée à 15° de roll
        hand = self._make_hand(detected=True, pan_deg=0.0, tilt_deg=0.0, roll_deg=15.0)
        speeds = []
        for _ in range(30):
            res = controller.step(hand, q, now=t, dt=0.05, actual_joints_rad=q)
            q = res.target_joints_rad
            speeds.append(max(abs(s) for s in res.joint_speeds_deg_s))
            t += 0.05

        # Au début, l'inclinaison induit une commande, puis la vitesse s'annule
        self.assertGreater(speeds[1], 0.0)
        self.assertLess(speeds[-1], 0.01)
        self.assertEqual(res.status, "ALIGNED")


class TestUR3eVelocityControllerAnd100HzThread(unittest.TestCase):
    """
    Tests de validation du contrôleur en vitesse directe (forward_velocity_controller)
    et de la boucle de régulation 100 Hz dédiée (speedj streaming).
    """

    def test_ros_node_velocity_publishing(self):
        """Vérifie le formattage des messages Float64MultiArray pour forward_velocity_controller."""
        from ur3e_velocity.ur3e_ros_bridge import Float64MultiArray

        published_msgs = []

        class MockPublisher:
            def publish(self, msg):
                published_msgs.append(msg)

        class MockRosNode:
            def __init__(self):
                self.pub_forward_velocity = MockPublisher()
                self.is_velocity_mode_active = True

            def send_joint_velocities(self, velocities_rad_s):
                msg = Float64MultiArray()
                msg.data = [float(v) for v in velocities_rad_s]
                self.pub_forward_velocity.publish(msg)
                return True

        node = MockRosNode()
        cmd_vel = [0.05, -0.10, 0.15, -0.02, 0.0, 0.08]
        node.send_joint_velocities(cmd_vel)

        self.assertEqual(len(published_msgs), 1)
        self.assertEqual(len(published_msgs[0].data), 6)
        self.assertAlmostEqual(published_msgs[0].data[1], -0.10)
        self.assertAlmostEqual(published_msgs[0].data[5], 0.08)

    def test_ros_node_controller_switching_logic(self):
        """Vérifie la commutation entre scaled_joint_trajectory_controller et forward_velocity_controller."""
        class MockFuture:
            def __init__(self, ok=True):
                self._ok = ok
                self._cb = None

            def result(self):
                class Res:
                    ok = True
                return Res()

            def add_done_callback(self, cb):
                self._cb = cb
                cb(self)

        class MockClient:
            def __init__(self):
                self.last_req = None

            def service_is_ready(self):
                return True

            def call_async(self, req):
                self.last_req = req
                return MockFuture(ok=True)

        class MockNode:
            def __init__(self):
                self.cli_switch_controller = MockClient()
                self.active_controller = "scaled_joint_trajectory_controller"
                self.is_velocity_mode_active = False

            def get_logger(self):
                class L:
                    def info(self, m): pass
                    def warn(self, m): pass
                    def error(self, m): pass
                return L()

        node = MockNode()
        # Bascule vers vitesse
        from ur3e_velocity.ur3e_ros_bridge import SwitchController
        if SwitchController is not None:
            req = SwitchController.Request()
            req.activate_controllers = ["forward_velocity_controller"]
            req.deactivate_controllers = ["scaled_joint_trajectory_controller"]
            node.cli_switch_controller.call_async(req)
            self.assertEqual(node.cli_switch_controller.last_req.activate_controllers, ["forward_velocity_controller"])
            self.assertEqual(node.cli_switch_controller.last_req.deactivate_controllers, ["scaled_joint_trajectory_controller"])

    def test_100hz_servo_streaming_and_stop(self):
        """Vérifie que la boucle 100 Hz envoie les vitesses adéquates et se stabilise à zéro à l'alignement."""
        import threading
        import time

        velocities_sent = []
        trajectories_sent = []

        class MockNode:
            is_velocity_mode_active = True
            has_received_joints = True
            actual_ur_positions = {j: 0.0 for j in UR3E_JOINT_NAMES}

            def send_joint_velocities(self, v):
                velocities_sent.append(list(v))
                return True

            def send_joint_trajectory(self, q, duration_sec=0.1, target_velocities_rad_s=None):
                trajectories_sent.append(list(q))
                return True

        class MockStudio:
            def __init__(self):
                self.node = MockNode()
                self.hand_servo_enabled = True
                self.servo_thread_running = True
                self.servo_lock = threading.Lock()
                self.shared_hand_result = None
                self.shared_hand_timestamp = time.time()
                self.shared_hand_valid = True
                self.servo_target_joints_rad = [0.0] * 6
                self.last_servo_cmd_time = 0.0
                self._servo_is_holding = False
                self.last_servo_result = None
                self.cmd_omega_cam = np.zeros(3)
                self.ur_spinboxes = []
                self.servo_controller = UR3eHandVisualServoController(
                    mapping_mode="shoulder_elbow_50_50",
                    incline_source="tilt_and_roll",
                    deadband_deg=2.0,
                    gain=1.0,
                    ego_motion_compensation=True,
                    auto_center_camera=True
                )

            def _get_current_r_tool0_cam(self):
                return np.eye(3)

        studio = MockStudio()

        # 1. Main inclinée active -> streaming de vitesses non-nulles
        hand_active = HandTrackingResult(
            detected=True,
            palm_center_px=(320, 240),
            palm_3d_m=(0.0, 0.0, 0.45),
            palm_3d_cm=(0.0, 0.0, 45.0),
            landmarks_px=[],
            landmarks_3d=[],
            roll_deg=0.0,
            pan_deg=10.0,
            tilt_deg=12.0,
            normal_3d=np.array([0.0, 0.0, -1.0]),
            gesture="STOP (Paume)",
            pitch_deg=12.0,
            incline_deg=12.0
        )
        studio.shared_hand_result = hand_active

        # Simulation de 5 itérations de la boucle 100 Hz
        for _ in range(5):
            with studio.servo_lock:
                h_res = studio.shared_hand_result
            actual_rad = [studio.node.actual_ur_positions[j] for j in UR3E_JOINT_NAMES]
            step_res = studio.servo_controller.step(
                hand_result=h_res,
                current_joints_rad=studio.servo_target_joints_rad,
                now=time.time(),
                dt=0.010,
                R_tool0_cam=studio._get_current_r_tool0_cam(),
                actual_joints_rad=actual_rad
            )
            studio.servo_target_joints_rad = step_res.target_joints_rad
            if studio.node.is_velocity_mode_active:
                is_still = (step_res.status == "ALIGNED" or max(abs(s) for s in step_res.joint_speeds_deg_s) < 0.15)
                if is_still:
                    studio.node.send_joint_velocities([0.0] * 6)
                else:
                    studio.node.send_joint_velocities(step_res.joint_velocities_rad_s)

        self.assertGreater(len(velocities_sent), 0)
        # Des vitesses ont bien été envoyées pour suivre la main
        last_v = velocities_sent[-1]
        self.assertTrue(any(abs(v) > 0.001 for v in last_v))

        # 2. Main immobile alignée -> envoi de vitesse nulle pour maintien stable
        velocities_sent.clear()
        hand_still = HandTrackingResult(
            detected=True,
            palm_center_px=(320, 240),
            palm_3d_m=(0.0, 0.0, 0.45),
            palm_3d_cm=(0.0, 0.0, 45.0),
            landmarks_px=[],
            landmarks_3d=[],
            roll_deg=0.0,
            pan_deg=0.0,
            tilt_deg=0.0,
            normal_3d=np.array([0.0, 0.0, -1.0]),
            gesture="STOP (Paume)",
            pitch_deg=0.0,
            incline_deg=0.0
        )
        studio.shared_hand_result = hand_still
        # Décélération progressive vers l'alignement et arrêt complet
        t_sim = 2.0
        for _ in range(35):
            with studio.servo_lock:
                h_res = studio.shared_hand_result
            actual_rad = list(studio.servo_target_joints_rad)
            step_res = studio.servo_controller.step(
                hand_result=h_res,
                current_joints_rad=studio.servo_target_joints_rad,
                now=t_sim,
                dt=0.010,
                R_tool0_cam=studio._get_current_r_tool0_cam(),
                actual_joints_rad=actual_rad
            )
            studio.servo_target_joints_rad = step_res.target_joints_rad
            is_still = (step_res.status == "ALIGNED" or max(abs(s) for s in step_res.joint_speeds_deg_s) < 0.15)
            if is_still:
                studio.node.send_joint_velocities([0.0] * 6)
            else:
                studio.node.send_joint_velocities(step_res.joint_velocities_rad_s)
            t_sim += 0.010

        self.assertEqual(velocities_sent[-1], [0.0] * 6)
        self.assertEqual(step_res.status, "ALIGNED")

    def test_100hz_thread_frequency(self):
        """Vérifie que la boucle haute fréquence atteint ~100 Hz avec faible gigue."""
        import time

        period = 0.010
        ticks = 0
        t_start = time.perf_counter()
        next_tick = t_start

        for _ in range(40):
            now = time.perf_counter()
            slp = next_tick - now
            if slp > 0.001:
                time.sleep(slp)
            next_tick += period
            ticks += 1

        t_elapsed = time.perf_counter() - t_start
        freq = ticks / t_elapsed
        # La fréquence doit être proche de 100 Hz (entre 80 Hz et 115 Hz sur machine multitâche)
        self.assertGreater(freq, 80.0)
        self.assertLess(freq, 115.0)


class TestROS2JazzyAndOpenCVCompatibility(unittest.TestCase):
    """Vérifie la compatibilité Ubuntu 24.04 LTS / ROS 2 Jazzy / OpenCV 4.6+."""

    def test_opencv_aruco_compat_no_segfault(self):
        from perception.ur3e_vision_pipeline import create_aruco_detector_parameters
        params = create_aruco_detector_parameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.assertEqual(params.cornerRefinementMethod, cv2.aruco.CORNER_REFINE_SUBPIX)

        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        marker = cv2.aruco.generateImageMarker(d, 582, 100)
        self.assertEqual(marker.shape, (100, 100))

        padded = cv2.copyMakeBorder(marker, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        detector = cv2.aruco.ArucoDetector(d, params)
        corners, ids, _ = detector.detectMarkers(padded)
        self.assertIsNotNone(ids)
        self.assertEqual(int(ids.ravel()[0]), 582)

    def test_cellule_ur3e_launch_and_presets_resolution(self):
        import py_compile
        launch_path = os.path.join(ROS2_SRC_DIR, "ur3e_bringup", "launch", "cellule_ur3e.launch.py")
        self.assertTrue(os.path.isfile(launch_path), f"Missing {launch_path}")
        py_compile.compile(launch_path, doraise=True)
        for cfg_name in ("ur3e_poses_presets.json", "ur3e_d435.calib", "my_ur3e_calibration.yaml"):
            cfg_path = os.path.join(ROS2_SRC_DIR, "ur3e_bringup", "config", cfg_name)
            self.assertTrue(os.path.isfile(cfg_path), f"Missing {cfg_path}")

    def test_root_symlinks_and_pymoveit2_resolution(self):
        import subprocess
        cmd = (
            "import sys, os; "
            f"sys.path.insert(0, {os.path.join(ROS2_SRC_DIR, 'servoing')!r}); "
            "from servoing import ur3e_cartesian_moveit; "
            "assert ur3e_cartesian_moveit.PYMOVEIT2_AVAILABLE, 'PYMOVEIT2_AVAILABLE is False'; "
            f"assert os.path.isfile({os.path.join(ROS2_SRC_DIR, 'ur3e_bringup', 'config', 'ur3e_poses_presets.json')!r})"
        )
        res = subprocess.run(
            [sys.executable, "-c", cmd],
            cwd=os.path.join(ROS2_SRC_DIR, "servoing"),
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(res.returncode, 0, msg=res.stderr)

    def test_all_repository_xacro_files_expand(self):
        import shutil
        import subprocess
        if not shutil.which("xacro"):
            self.skipTest("xacro not found in PATH")
        xacro_files = [
            os.path.join(ROS2_SRC_DIR, "ur3e_bringup", "urdf", "ur3e_realsense.urdf.xacro"),
            os.path.join(ROS2_SRC_DIR, "ur_sim", "urdf", "ur3e.urdf.xacro"),
            os.path.join(ROS2_SRC_DIR, "ur_sim", "urdf", "ur3e_gripper.urdf.xacro"),
            os.path.join(ROS2_SRC_DIR, "ur_sim", "urdf", "robotiq_2f_85_gripper.urdf.xacro"),
            os.path.join(ROS2_SRC_DIR, "ur_moveit", "config", "ur.urdf.xacro"),
        ]
        for xf in xacro_files:
            res = subprocess.run(
                ["xacro", xf, "ur_type:=ur3e", "name:=ur"],
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(res.returncode, 0, msg=f"xacro failed on {xf}: {res.stderr}")
            self.assertIn("<robot", res.stdout)


class TestAutoArucoAndObjectVisualServoing(unittest.TestCase):
    """Vérifie l'Auto-Detect ArUco multi-dictionnaires et la Phase 1 (IBVS / PBVS / Hybride 2.5D)."""

    def test_auto_detect_aruco_switches_dictionary(self):
        intr = CameraIntrinsics.default_realsense_d435()
        det = ArucoCalibrationDetector(dict_id=ArucoCalibrationDetector.AUTO_DETECT_ID, marker_size_m=0.100)
        self.assertTrue(det.auto_detect)

        # 1. Marqueur DICT_4X4_50 (ID 7)
        d4 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        m4 = cv2.aruco.generateImageMarker(d4, 7, 160)
        img4 = np.full((480, 640, 3), 255, dtype=np.uint8)
        img4[160:320, 240:400] = cv2.cvtColor(m4, cv2.COLOR_GRAY2BGR)
        res4 = det.detect(img4, intr)
        self.assertEqual(len(res4), 1)
        self.assertEqual(res4[0].marker_id, 7)
        self.assertEqual(det.dict_id, cv2.aruco.DICT_4X4_50)
        self.assertEqual(det.detected_dict_name, "DICT_4X4_50")

        # 2. Changement de marqueur vers DICT_6X6_250 (ID 42)
        d6 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
        m6 = cv2.aruco.generateImageMarker(d6, 42, 160)
        img6 = np.full((480, 640, 3), 255, dtype=np.uint8)
        img6[160:320, 240:400] = cv2.cvtColor(m6, cv2.COLOR_GRAY2BGR)
        res6 = det.detect(img6, intr)
        self.assertEqual(len(res6), 1)
        self.assertEqual(res6[0].marker_id, 42)
        self.assertEqual(det.dict_id, cv2.aruco.DICT_6X6_250)
        self.assertEqual(det.detected_dict_name, "DICT_6X6_250")

    def test_object_servo_ibvs_pbvs_hybrid_modes(self):
        from servoing.ur3e_object_servo_controller import UR3eObjectVisualServoController, ObjectTarget

        q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]
        target_offset = ObjectTarget(
            source="aruco",
            label="ArUco #582",
            center_px=(420.0, 180.0),
            pos_cam_m=(0.07, -0.04, 0.45),
            orientation_deg=15.0,
        )
        target_aligned = ObjectTarget(
            source="aruco",
            label="ArUco #582",
            center_px=(320.5, 240.5),
            pos_cam_m=(0.0, 0.0, 0.35),
            orientation_deg=0.5,
        )

        for mode, expected_status in [
            ("IBVS", "TRACKING_IBVS"),
            ("PBVS", "TRACKING_PBVS"),
            ("HYBRID_25D", "TRACKING_HYBRID"),
        ]:
            ctrl = UR3eObjectVisualServoController(mode=mode, gain=0.85, desired_z_m=0.35, max_joint_speed_deg_s=15.0)
            t = 1.0
            for _ in range(15):
                res = ctrl.compute_step(q_obs, target_offset, now=t)
                t += 0.01
            self.assertEqual(res.status, expected_status)
            self.assertTrue(any(abs(v) > 1e-3 for v in res.joint_velocities_rad_s))
            self.assertLessEqual(max(abs(s) for s in res.joint_speeds_deg_s), 15.05)

            # Convergence dans la zone morte -> ALIGNED
            for _ in range(40):
                res_al = ctrl.compute_step(q_obs, target_aligned, now=t)
                t += 0.01
            self.assertEqual(res_al.status, "ALIGNED")
            self.assertAlmostEqual(max(abs(v) for v in res_al.joint_velocities_rad_s), 0.0, places=4)

    def test_object_servo_watchdog_and_estop(self):
        from servoing.ur3e_object_servo_controller import UR3eObjectVisualServoController, ObjectTarget

        q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]
        target = ObjectTarget(source="shape", label="Circle Blue", center_px=(450.0, 300.0), pos_cam_m=(0.09, 0.04, 0.42))
        ctrl = UR3eObjectVisualServoController(mode="HYBRID_25D", watchdog_timeout_s=0.25)

        t = 10.0
        for _ in range(10):
            ctrl.compute_step(q_obs, target, now=t)
            t += 0.01

        # Perte de cible -> watchdog tient à vitesse nulle après timeout
        res_lost = ctrl.compute_step(q_obs, None, now=t + 0.40)
        self.assertEqual(res_lost.status, "WATCHDOG_HOLD")
        self.assertEqual(res_lost.joint_velocities_rad_s, [0.0] * 6)

        # Arrêt d'urgence immédiat
        ctrl.emergency_stop()
        res_estop = ctrl.compute_step(q_obs, target, now=t + 0.45)
        self.assertEqual(res_estop.status, "ESTOP")
        self.assertEqual(res_estop.joint_velocities_rad_s, [0.0] * 6)


class TestGemma4AssistantAndContourPickMove(unittest.TestCase):
    """Vérifie l'analyse des contours de préhension, Gemma 4 et la FSM Pick-and-Move."""

    def test_contour_grasp_analysis_on_aruco_and_shape(self):
        from servoing.ur3e_gem4_assistant import analyze_target_grasp_contour, draw_grasp_contour_overlay

        intr = CameraIntrinsics.default_realsense_d435()
        engine = VisionEngine(marker_size_m=0.100, aruco_dict_id=-1, enable_shapes=True, enable_aruco=True, enable_hand=False)
        q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]

        # 1. Scène avec marqueur ArUco DICT_5X5_1000 #582
        img = np.full((480, 640, 3), 255, dtype=np.uint8)
        d5 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        marker = cv2.aruco.generateImageMarker(d5, 582, 160)
        img[160:320, 240:400] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        vis_res = engine.process_frame(img)

        plan_aruco = analyze_target_grasp_contour(vis_res, q_obs, intrinsics=intr, target_type="aruco", dict_name="DICT_5X5_1000 (#582)")
        self.assertIsNotNone(plan_aruco)
        self.assertEqual(plan_aruco.marker_id, 582)
        self.assertGreater(plan_aruco.grasp_width_mm, 50.0)
        self.assertLess(plan_aruco.grasp_width_mm, 150.0)
        self.assertNotEqual(plan_aruco.left_jaw_px, plan_aruco.right_jaw_px)
        out = draw_grasp_contour_overlay(img.copy(), plan_aruco)
        self.assertEqual(out.shape, img.shape)

        # 2. Scène avec forme géométrique (rectangle vert incliné)
        img_shape = np.full((480, 640, 3), 240, dtype=np.uint8)
        cv2.rectangle(img_shape, (260, 200), (380, 260), (0, 180, 0), -1)
        vis_shape = engine.process_frame(img_shape)
        plan_shape = analyze_target_grasp_contour(vis_shape, q_obs, intrinsics=intr, target_type="shape")
        self.assertIsNotNone(plan_shape)
        self.assertEqual(plan_shape.source, "shape")
        self.assertGreater(plan_shape.grasp_width_mm, 10.0)

    def test_gemma4_agent_intent_parsing_and_scene_grounding(self):
        from servoing.ur3e_gem4_assistant import Gemma4AgentClient, ContourGraspPlan

        client = Gemma4AgentClient()
        plan = ContourGraspPlan(
            source="aruco",
            label="ArUco #582",
            marker_id=582,
            center_px=(320, 240),
            left_jaw_px=(260, 240),
            right_jaw_px=(380, 240),
            contour_pts=np.array([[260, 180], [380, 180], [380, 300], [260, 300]], dtype=np.float32),
            grasp_angle_deg=2.5,
            grasp_width_mm=100.0,
            pos_cam_m=(0.0, 0.0, 0.35),
            pos_base_m=(0.25, 0.12, 0.05),
            dict_name="DICT_5X5_1000 (#582)",
        )

        intent = client.query(
            "Détecte l'ArUco, observe ses contours pour savoir où le saisir, saisis-le et déplace-le à droite",
            grasp_plan=plan,
            use_ollama=False,
        )
        self.assertEqual(intent.action, "pick_and_move")
        self.assertEqual(intent.target_type, "aruco")
        self.assertEqual(intent.move_direction, "right")
        self.assertIn("ArUco #582", intent.reply_fr)
        self.assertIn("100 mm", intent.reply_fr)

        intent_obs = client.query("Observe les contours du marqueur", grasp_plan=plan, use_ollama=False)
        self.assertEqual(intent_obs.action, "observe_contours")
        self.assertIn("mâchoire G=(260, 240)", intent_obs.reply_fr)

        intent_stop = client.query("Arrêt d'urgence stop", grasp_plan=plan, use_ollama=False)
        self.assertEqual(intent_stop.action, "stop")

    def test_autonomous_pick_and_move_fsm_full_cycle(self):
        from servoing.ur3e_gem4_assistant import UR3eAutonomousPickAndMoveFSM, ContourGraspPlan
        from servoing.ur3e_object_servo_controller import ObjectTarget

        fsm = UR3eAutonomousPickAndMoveFSM(min_z_base_m=0.06)
        q_obs = [0.0, -1.2, 1.4, -1.7, -1.57, 0.0]
        plan = ContourGraspPlan(
            source="aruco",
            label="ArUco #582",
            marker_id=582,
            center_px=(320, 240),
            left_jaw_px=(260, 240),
            right_jaw_px=(380, 240),
            contour_pts=np.array([[260, 180], [380, 180], [380, 300], [260, 300]], dtype=np.float32),
            grasp_angle_deg=12.0,
            grasp_width_mm=100.0,
            pos_cam_m=(0.0, 0.0, 0.35),
            pos_base_m=(0.25, 0.10, 0.06),
        )
        tgt = ObjectTarget(
            source="aruco",
            label="ArUco #582",
            center_px=(320.0, 240.0),
            pos_cam_m=(0.0, 0.0, 0.35),
            orientation_deg=0.5,
        )

        t = 100.0
        fsm.start_mission(target_type="aruco", move_direction="left", observe_only=False, now=t)
        seen_states = {fsm.state}
        seen_gripper = []
        seen_traj = 0

        for _ in range(150):
            t += 0.10
            cmd = fsm.step(q_obs, plan, tgt, now=t)
            seen_states.add(fsm.state)
            if cmd.cmd_type == "trajectory":
                seen_traj += 1
                self.assertEqual(len(cmd.values), 6)
                q_obs = list(cmd.values)
            elif cmd.cmd_type == "gripper":
                seen_gripper.append(cmd.gripper_state)
            elif cmd.cmd_type == "done":
                break

        self.assertEqual(fsm.state, "COMPLETED")
        self.assertIn("SCAN_AND_OBSERVE", seen_states)
        self.assertIn("PRE_GRASP_APPROACH", seen_states)
        self.assertIn("DESCEND_AND_GRASP", seen_states)
        self.assertIn("LIFT_AND_MOVE", seen_states)
        self.assertIn("RELEASE_AND_RETRACT", seen_states)
        self.assertEqual(seen_gripper, ["CLOSE", "OPEN"])
        self.assertGreaterEqual(seen_traj, 5)

    def test_mark_and_latch_ignores_distractor_and_preserves_workcell_posture_branch(self):
        from servoing.ur3e_gem4_assistant import (
            ContourGraspPlan,
            UR3eAutonomousPickAndMoveFSM,
            _compute_tool0_fk_and_jacobian,
            check_workcell_obstacles,
            latch_target_from_observations,
            solve_ur3e_ik_dls,
        )
        from ur3e_bringup.ur3e_gripper_2fg7 import TCP_2FG_OFFSET_M

        # 1. Posture réelle de la cellule (Photos 1-3 : Obs_Table [-90°, -120°, -60°, -90°, +90°, 0°], J3 < 0, J5 = +90°)
        q_workcell = [math.radians(a) for a in [-90.0, -120.0, -60.0, -90.0, 90.0, 0.0]]
        p_tcp0, R0, _ = _compute_tool0_fk_and_jacobian(q_workcell, tcp_offset_m=TCP_2FG_OFFSET_M)
        self.assertGreater(p_tcp0[1], 0.35)  # Y_base_link > +0.35 m (au-dessus du bureau beige)
        self.assertAlmostEqual(float(R0[2, 2]), -1.0, places=3)  # Z_tool0 vertical vers le bas

        # Résolution IK vers une cible sur le bureau beige : doit PRÉSERVER J3 < 0 et J5 = +90° (aucun retournement de coude !)
        tgt_desk = (float(p_tcp0[0] + 0.02), float(p_tcp0[1] - 0.03), 0.10)
        q_sol, err_m = solve_ur3e_ik_dls(q_workcell, tgt_desk)
        self.assertLess(err_m, 0.005)
        self.assertLess(q_sol[2], 0.0)  # J3 reste strictement négatif !
        self.assertAlmostEqual(math.degrees(q_sol[4]), 90.0, places=2)  # J5 reste à +90° !

        # 2. Vérification de la carte d'obstacles de la cellule (écran Dell, automate PLC, mini-convoyeur)
        ok_desk, _ = check_workcell_obstacles((0.10, 0.38, 0.10))
        self.assertTrue(ok_desk)
        ok_monitor, msg_mon = check_workcell_obstacles((-0.32, 0.35, 0.20))
        self.assertFalse(ok_monitor)
        self.assertIn("Dell", msg_mon)
        ok_plc, msg_plc = check_workcell_obstacles((0.0, -0.30, 0.15))
        self.assertFalse(ok_plc)
        self.assertIn("PLC", msg_plc)

        # 3. Marquage & verrouillage (Look-Mark-Latch) : filtre un faux-positif sur l'écran Dell
        # et ignore toute forme parasite apparaissant pendant le mouvement
        aruco_obs = ContourGraspPlan(
            source="aruco",
            label="ArUco #582",
            marker_id=582,
            center_px=(320, 240),
            left_jaw_px=(270, 240),
            right_jaw_px=(370, 240),
            contour_pts=np.array([[270, 190], [370, 190], [370, 290], [270, 290]], dtype=np.float32),
            grasp_angle_deg=5.0,
            grasp_width_mm=85.0,
            pos_cam_m=(0.0, 0.0, 0.30),
            pos_base_m=(0.12, 0.38, 0.10),
        )
        monitor_distractor = ContourGraspPlan(
            source="shape",
            label="Rectangle Black",
            marker_id=None,
            center_px=(100, 100),
            left_jaw_px=(50, 100),
            right_jaw_px=(150, 100),
            contour_pts=np.array([[50, 50], [150, 50], [150, 150], [50, 150]], dtype=np.float32),
            grasp_angle_deg=0.0,
            grasp_width_mm=120.0,
            pos_cam_m=(-0.20, 0.10, 0.45),
            pos_base_m=(-0.35, 0.35, 0.20),  # Dans la boîte d'obstacle de l'écran Dell !
        )
        latched, is_safe, _ = latch_target_from_observations([aruco_obs, monitor_distractor, aruco_obs, aruco_obs])
        self.assertTrue(is_safe)
        self.assertIsNotNone(latched)
        self.assertTrue(latched.is_latched)
        self.assertEqual(latched.label, "ArUco #582")

        # Étape 1 : Marquer uniquement (mark_only=True) -> état MARKED_LATCHED
        fsm = UR3eAutonomousPickAndMoveFSM(min_z_base_m=0.06, safe_pick_z_m=0.10)
        t = 200.0
        fsm.start_mission(target_type="auto", mark_only=True, now=t)
        for _ in range(8):
            t += 0.12
            fsm.step(q_workcell, aruco_obs, None, now=t)
        self.assertEqual(fsm.state, "MARKED_LATCHED")
        self.assertEqual(fsm.locked_grasp_plan.label, "ArUco #582")

        # Étape 2 : Lancer la saisie sur la cible marquée alors que la caméra ne voit plus l'ArUco
        # et détecte à la place une forme noire parasite (monitor_distractor) !
        fsm.start_mission(target_type="auto", mark_only=False, observe_only=False, now=t)
        self.assertEqual(fsm.state, "PRE_GRASP_APPROACH")
        for _ in range(120):
            t += 0.10
            cmd = fsm.step(q_workcell, monitor_distractor, None, now=t)
            if cmd.cmd_type == "trajectory":
                q_workcell = list(cmd.values)
            elif cmd.cmd_type == "done":
                break
        self.assertEqual(fsm.state, "COMPLETED")
        # La cible verrouillée est restée ArUco #582 du début à la fin sans jamais basculer sur Rectangle Black !
        self.assertEqual(fsm.locked_grasp_plan.label, "ArUco #582")

    def test_2fg7_tcp_offset_and_cartesian_linear_waypoints(self):
        from ur3e_bringup.ur3e_gripper_2fg7 import TCP_2FG_OFFSET_M, TCP_2FG_OFFSET_MM
        from servoing.ur3e_gem4_assistant import (
            _compute_tool0_fk_and_jacobian,
            compute_cartesian_linear_waypoints,
        )

        self.assertEqual(TCP_2FG_OFFSET_MM, (-2.41, 2.77, 146.95))
        q_obs = [0.0, -1.2, 1.4, -1.77, -1.57, 0.0]

        p_flange, R_tool0, _ = _compute_tool0_fk_and_jacobian(q_obs, tcp_offset_m=None)
        p_2fg, _, _ = _compute_tool0_fk_and_jacobian(q_obs, tcp_offset_m=TCP_2FG_OFFSET_M)

        # La distance entre la bride tool0 et le bout de la pince 2FG7 doit être ||(-2.41, 2.77, 146.95)|| mm
        dist_mm = float(np.linalg.norm(p_2fg - p_flange)) * 1000.0
        expected_norm_mm = math.sqrt((-2.41) ** 2 + 2.77 ** 2 + 146.95 ** 2)
        self.assertAlmostEqual(dist_mm, expected_norm_mm, places=3)

        # Vérifie que solve_ur3e_ik_dls et compute_cartesian_linear_waypoints placent le TCP 2FG7 sur la cible
        target_tcp = (float(p_2fg[0] + 0.02), float(p_2fg[1] - 0.02), float(p_2fg[2] - 0.04))
        wps = compute_cartesian_linear_waypoints(q_obs, target_tcp, num_waypoints=5, min_z_base_m=0.02)
        self.assertEqual(len(wps), 5)
        p_reached, _, _ = _compute_tool0_fk_and_jacobian(wps[-1], tcp_offset_m=TCP_2FG_OFFSET_M)
        self.assertLess(float(np.linalg.norm(p_reached - np.array(target_tcp))), 0.005)


class TestPrecisionFixesAndStepPipelines(unittest.TestCase):
    """Tests des correctifs de précision cinématique, vision, IK/obstacles, servoing 4-coins et Steps 1-4."""

    def test_j6_camera_yaw_calibration_transform(self):
        from ur3e_velocity.ur3e_kinematics import camera_grasp_angle_to_j6_delta_rad
        # Un axe de saisie horizontal dans l'image (0 deg) doit être transformé par +87.92 deg vers J6 tool0
        j6_deg = math.degrees(camera_grasp_angle_to_j6_delta_rad(0.0))
        self.assertAlmostEqual(j6_deg, 87.92, delta=0.25)

    def test_opposite_hemisphere_ik_and_post_yaw_tcp_accuracy(self):
        from servoing.ur3e_gem4_assistant import _compute_tool0_fk_and_jacobian, solve_ur3e_ik_dls, check_robot_links_obstacles
        from ur3e_bringup.ur3e_gripper_2fg7 import TCP_2FG_OFFSET_M

        # 1. Cible dans l'hémisphère X opposé depuis une posture sur -X
        q_neg_x = [math.radians(a) for a in [0.0, -110.0, -60.0, -100.0, 90.0, 0.0]]
        tgt_pos_x = (0.25, 0.10, 0.12)
        q_sol, err_m = solve_ur3e_ik_dls(q_neg_x, tgt_pos_x, target_yaw_delta_rad=math.radians(45.0))
        self.assertLess(err_m, 0.004, f"IK hémisphère opposé doit converger < 4mm (obtenu {err_m*1000:.1f}mm)")

        # 2. Précision XY du TCP 2FG7 après rotation J6 de 90° (compense offset (-2.41, +2.77) mm)
        q_obs = [math.radians(a) for a in [-90.0, -115.0, -65.0, -90.0, 90.0, 0.0]]
        p_0, _, _ = _compute_tool0_fk_and_jacobian(q_obs, tcp_offset_m=TCP_2FG_OFFSET_M)
        tgt_rot = (float(p_0[0]), float(p_0[1]), float(p_0[2] - 0.05))
        q_yaw, err_yaw = solve_ur3e_ik_dls(q_obs, tgt_rot, target_yaw_delta_rad=math.radians(90.0))
        self.assertLess(err_yaw, 0.002, f"Erreur TCP 2FG7 après yaw 90° trop élevée: {err_yaw*1000:.2f}mm")

        # 3. Détection de collision segment sur l'automate PLC
        q_plc = [math.radians(a) for a in [90.0, -115.0, -65.0, -90.0, 90.0, 0.0]]
        ok_links, msg_links = check_robot_links_obstacles(q_plc)
        self.assertFalse(ok_links)
        self.assertTrue("PLC" in msg_links or "Convoyeur" in msg_links)

    def test_ray_plane_projection_and_intrinsics_preservation(self):
        from ur3e_velocity.ur3e_kinematics import compute_ur3e_camera_jacobian
        intr = CameraIntrinsics()
        intr.set_from_camera_info(603.84, 603.90, 333.57, 240.0, 640, 480, [0.05, -0.1, 0.0, 0.0, 0.0])
        intr.scale_to_resolution(1280, 960)
        self.assertAlmostEqual(intr.fx, 603.84 * 2.0, places=2)
        self.assertAlmostEqual(float(intr.dist_coeffs[0]), 0.05, places=5)

        intr640 = CameraIntrinsics(fx=603.84, fy=603.90, cx=333.57, cy=240.0)
        q_tilt = [math.radians(a) for a in [-90.0, -105.0, -60.0, -95.0, 90.0, 0.0]]
        p_cam, R_bc, _ = compute_ur3e_camera_jacobian(q_tilt)
        hit = intr640.pixel_to_table_3d(333.57, 240.0, p_cam, R_bc, table_z_base_m=0.0)
        self.assertIsNotNone(hit)
        _, p_base = hit
        self.assertAlmostEqual(p_base[2], 0.0, places=4)

    def test_fsm_aborts_on_obstacle_destination(self):
        from servoing.ur3e_gem4_assistant import ContourGraspPlan, UR3eAutonomousPickAndMoveFSM
        q_obs = [math.radians(a) for a in [-90.0, -120.0, -60.0, -90.0, 90.0, 0.0]]
        # Cible sûre sur le bureau (-0.10, +0.32, 0.10) : "back" (-0.09m en X) entre dans la boîte Ecran Dell (X <= -0.16)
        obs = ContourGraspPlan(
            source="aruco", label="ArUco #582", marker_id=582, center_px=(320, 240),
            left_jaw_px=(270, 240), right_jaw_px=(370, 240),
            contour_pts=np.array([[270, 190], [370, 190], [370, 290], [270, 290]], dtype=np.float32),
            grasp_angle_deg=0.0, grasp_width_mm=90.0, pos_cam_m=(0.0, 0.0, 0.30),
            pos_base_m=(-0.10, 0.32, 0.10),
        )
        fsm = UR3eAutonomousPickAndMoveFSM(min_z_base_m=0.06, safe_pick_z_m=0.10)
        t = 10.0
        fsm.start_mission(target_type="aruco", move_direction="back", now=t)
        for _ in range(120):
            t += 0.10
            cmd = fsm.step(q_obs, obs, None, now=t)
            if cmd.cmd_type == "trajectory":
                q_obs = list(cmd.values)
            if fsm.state in ("ABORTED", "COMPLETED"):
                break
        self.assertEqual(fsm.state, "ABORTED")
        self.assertIn("Destination", fsm.status_message)

    def test_step1_to_step4_calibration_sfm_and_servo_benchmarks(self):
        from calibration.calibrate_camera_intrinsics import calibrate_chessboard_images, generate_synthetic_chessboard_dataset
        from calibration.calibrate_hand_eye import benchmark_hand_eye_solvers, generate_synthetic_hand_eye_dataset
        from perception.sfm_pose_estimator import run_synthetic_sfm_self_test
        from servoing.benchmark_step4_servo import simulate_servo_mode

        # Step 1 : Calibration intrinsèque échiquier
        imgs = generate_synthetic_chessboard_dataset(num_views=8, pattern_size=(7, 5), square_size_m=0.025)
        rep1 = calibrate_chessboard_images(imgs, pattern_size=(7, 5), square_size_m=0.025)
        self.assertLess(rep1.rmse_reprojection_px, 0.5)

        # Step 2 : 5 solveurs Hand-Eye
        R_g2b, t_g2b, R_t2c, t_t2c = generate_synthetic_hand_eye_dataset(num_poses=12)
        he_res = benchmark_hand_eye_solvers(R_g2b, t_g2b, R_t2c, t_t2c)
        self.assertEqual(len(he_res), 5)
        for m in he_res:
            self.assertLess(m.consistency_trans_std_mm, 2.0)

        # Step 3 : Structure-from-Motion RGB-only (vérifie la jauge d'échelle métrique Z_base)
        sfm_res = run_synthetic_sfm_self_test()
        self.assertTrue(sfm_res.success)
        self.assertGreaterEqual(sfm_res.num_points_3d, 20)
        self.assertLess(sfm_res.mean_reprojection_err_px, 1.0)
        self.assertLess(abs(sfm_res.object_center_base_m[2] - 0.02), 0.003)

        # Step 4 : Convergence boucle fermée IBVS (4 coins) / PBVS / HYBRID_25D (inclut assiette < 2°)
        for mode in ("IBVS", "PBVS", "HYBRID_25D"):
            s, _ = simulate_servo_mode(mode=mode, max_steps=600)
            self.assertTrue(s.converged, f"{mode} n'a pas convergé en 6s (err={s.final_err_px}px)")
            self.assertLess(s.final_err_px, 2.5)
            self.assertLess(abs(s.final_dz_mm), 4.0)
            self.assertLess(s.final_tilt_err_deg, 2.0, f"{mode} assiette résiduelle trop élevée: {s.final_tilt_err_deg}°")

    def test_j1_azimuth_jaw_invariance_and_ibvs_rectangle_safety(self):
        from ur3e_velocity.ur3e_kinematics import camera_grasp_angle_to_j6_delta_rad, compute_ur3e_camera_jacobian, compute_ur3e_fk_base_link
        from servoing.ur3e_gem4_assistant import solve_ur3e_ik_dls, plan_cartesian_linear_waypoints_safe
        from servoing.ur3e_object_servo_controller import ObjectTarget, UR3eObjectVisualServoController

        # 1. Orientation mors invariante lors d'un changement d'azimut J1 (0° -> cible décalée)
        q_obs = [math.radians(a) for a in [0.0, -90.0, -90.0, -90.0, 90.0, 0.0]]
        _, R_cam_obs, _ = compute_ur3e_camera_jacobian(q_obs)
        u_base_target = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        u_cam = R_cam_obs.T @ u_base_target
        ang_img = math.degrees(math.atan2(float(u_cam[1]), float(u_cam[0])))
        j6_delta = camera_grasp_angle_to_j6_delta_rad(ang_img)

        q_sol, err_m = solve_ur3e_ik_dls(
            q_obs, (0.25, 0.10, 0.18), target_yaw_delta_rad=j6_delta,
            target_jaw_axis_base=tuple(u_base_target.tolist()),
        )
        self.assertLess(err_m, 0.003)
        _, R_sol, _, _ = compute_ur3e_fk_base_link(q_sol)
        misalign_deg = math.degrees(math.acos(min(1.0, abs(float(np.dot(R_sol[:, 0], u_base_target))))))
        self.assertLess(misalign_deg, 1.0, f"Désalignement mors malgré changement J1: {misalign_deg:.2f}°")

        # 1b. Trajectoire linéaire sur le bureau (+Y) avec rotation azimutale J1
        q_desk = [math.radians(a) for a in [-90.0, -115.0, -65.0, -90.0, 90.0, 0.0]]
        _, R_cam_desk, _ = compute_ur3e_camera_jacobian(q_desk)
        u_cam_desk = R_cam_desk.T @ u_base_target
        ang_desk = math.degrees(math.atan2(float(u_cam_desk[1]), float(u_cam_desk[0])))
        j6_desk = camera_grasp_angle_to_j6_delta_rad(ang_desk)

        wps, _, ok_wp, err_wp = plan_cartesian_linear_waypoints_safe(
            q_desk, (0.05, 0.34, 0.14), target_yaw_delta_rad=j6_desk,
            num_waypoints=5, target_jaw_axis_base=tuple(u_base_target.tolist()),
        )
        self.assertTrue(ok_wp, f"Trajectoire linéaire rejetée: {err_wp}")
        _, R_wp_end, _, _ = compute_ur3e_fk_base_link(wps[-1])
        wp_misalign = math.degrees(math.acos(min(1.0, abs(float(np.dot(R_wp_end[:, 0], u_base_target))))))
        self.assertLess(wp_misalign, 1.0)

        # 2. IBVS sur forme rectangulaire (source='shape') ne génère pas de vitesse Z parasite
        ctrl = UR3eObjectVisualServoController(mode="IBVS", control_depth=False, control_yaw=True)
        rect_corners = [(290.0, 220.0), (370.0, 220.0), (370.0, 260.0), (290.0, 260.0)]
        tgt_rect = ObjectTarget(
            source="shape", label="Rectangle Vert",
            center_px=(330.0, 240.0), pos_cam_m=(0.006, 0.0, 0.40),
            orientation_deg=0.0, corners_px=rect_corners,
        )
        res_rect = ctrl.compute_step(q_obs, tgt_rect, now=0.01)
        self.assertLess(abs(res_rect.camera_twist[2]), 0.005, "IBVS sur rectangle ne doit pas commander de vz parasite")

    def test_ros_bridge_switch_controller_failure_and_charuco_calib(self):
        import threading
        from ur3e_velocity.ur3e_ros_bridge import UR3eStudioRosNode
        from calibration.calibrate_camera_intrinsics import calibrate_charuco_images, FACTORY_D435_DEFAULTS

        # 1. Vérifier que _switch_controllers retourne False si ok=False ou timeout
        class _DummyCli:
            def service_is_ready(self):
                return True
            def call_async(self, _req):
                class _Fut:
                    def add_done_callback(self, cb):
                        class _Res:
                            ok = False
                        class _R:
                            def result(self):
                                return _Res()
                        cb(_R())
                return _Fut()

        dummy = object.__new__(UR3eStudioRosNode)
        dummy._switch_lock = threading.Lock()
        dummy.cli_switch_controller = _DummyCli()
        dummy.active_controller = "scaled_joint_trajectory_controller"
        dummy.is_velocity_mode_active = False
        dummy.get_logger = lambda: type("L", (), {"info": lambda *a: None, "warn": lambda *a: None, "error": lambda *a: None})()

        class _ReqCls:
            class Request:
                BEST_EFFORT = 1
                def __init__(self):
                    self.activate_controllers = []
                    self.deactivate_controllers = []
                    self.strictness = 1

        import ur3e_velocity.ur3e_ros_bridge as urb
        orig_sc = urb.SwitchController
        urb.SwitchController = _ReqCls
        try:
            ok_res = UR3eStudioRosNode._switch_controllers(
                dummy, ["forward_velocity_controller"], ["scaled_joint_trajectory_controller"], True, wait_timeout_s=0.2
            )
            self.assertFalse(ok_res)
        finally:
            urb.SwitchController = orig_sc

        # 2. Calibration intrinsèque ChArUco synthétique (Step 1)
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        if hasattr(cv2.aruco, "CharucoBoard_create"):
            board = cv2.aruco.CharucoBoard_create(7, 5, 0.030, 0.022, aruco_dict)
            board_img = board.draw((700, 500), marginSize=30)
        else:
            board = cv2.aruco.CharucoBoard((7, 5), 0.030, 0.022, aruco_dict)
            board_img = board.generateImage((700, 500), marginSize=30)
        K_true = np.array([
            [FACTORY_D435_DEFAULTS["fx"], 0.0, FACTORY_D435_DEFAULTS["cx"]],
            [0.0, FACTORY_D435_DEFAULTS["fy"], FACTORY_D435_DEFAULTS["cy"]],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        bw, bh = 7 * 0.030, 5 * 0.030
        src_pts = np.array([[0, 0], [700, 0], [700, 500], [0, 500]], dtype=np.float32)
        obj_c = np.array([[-bw/2, -bh/2, 0], [bw/2, -bh/2, 0], [bw/2, bh/2, 0], [-bw/2, bh/2, 0]], dtype=np.float32)
        ch_imgs = []
        for k in range(8):
            ang = 2.0 * math.pi * k / 8.0
            rv = np.array([0.32 * math.sin(ang), 0.32 * math.cos(ang), 0.15 * math.sin(2.0 * ang)])
            tv = np.array([0.03 * math.cos(ang), 0.02 * math.sin(ang), 0.42 + 0.04 * (k % 2)])
            proj, _ = cv2.projectPoints(obj_c, rv, tv, K_true, np.zeros(5))
            H = cv2.getPerspectiveTransform(src_pts, proj.reshape(4, 2).astype(np.float32))
            warped = cv2.warpPerspective(board_img, H, (640, 480), borderValue=200)
            ch_imgs.append(cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR))
        rep_ch = calibrate_charuco_images(ch_imgs, squares_x=7, squares_y=5, square_size_m=0.030, marker_size_m=0.022)
        self.assertLess(rep_ch.rmse_reprojection_px, 0.6)


def main():
    unittest.main(verbosity=2)


if __name__ == "__main__":
    main()
