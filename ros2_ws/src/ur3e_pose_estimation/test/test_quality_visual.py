import numpy as np
from helpers import CAM, MODEL, pnp_camera

from ur3e_perception.core import synthetic as S
from ur3e_perception.core.aruco import ArucoConfig, ArucoMarkerDetector
from ur3e_perception.core.detection import TargetMonitor
from ur3e_perception.core.quality import edge_support
from ur3e_pose_estimation.core import records
from ur3e_pose_estimation.core.desired import DesiredPose
from ur3e_pose_estimation.core.estimator import MarkerPoseEstimator
from ur3e_pose_estimation.core.visualization import draw_pose


def render(T, occl=None, seed=0):
    img, gt = S.render(CAM, [S.SyntheticMarker(0, 0.05, T)], texture_seed=seed)
    if occl is not None:
        img = S.occlude_plane_region(img, CAM.K, T, S.corner_occluder(0.05, occl, 1), value=120)
    return img, gt


def test_edge_support_clean_high_occluded_low_flat_zero():
    T = S.facing_pose(0.01, 0, 0.35, tilt_x=0.3, inplane=0.4)
    det = ArucoMarkerDetector(ArucoConfig(edge_support=False))
    img, gt = render(T)
    assert edge_support(img, gt[0].corners, 4).score > 0.95
    occ, _ = render(T, occl=0.2)
    c = det.detect(occ).detections[0].keypoints
    assert edge_support(occ, c, 4).score < 0.85
    assert edge_support(np.full((480, 640), 128, np.uint8), gt[0].corners, 4).score == 0.0


def test_detector_fills_score():
    img, _ = render(S.facing_pose(0, 0, 0.35))
    d = ArucoMarkerDetector().detect(img).detections[0]
    assert d.score is not None and d.score > 0.95
    assert ArucoMarkerDetector(ArucoConfig(edge_support=False)).detect(img).detections[0].score is None


def test_full_chain_on_rendered_image_and_overlay():
    T = S.facing_pose(0.01, -0.01, 0.3, tilt_x=0.35, tilt_y=0.1, inplane=0.5)
    img, _ = render(T)
    f = ArucoMarkerDetector().detect(img, stamp=1.0, frame_id='camera_color_optical_frame')
    st = TargetMonitor('aruco_marker', 0).update(f)
    cam = pnp_camera()
    r = MarkerPoseEstimator(MODEL).estimate(st, f.image_size, f.frame_id, cam, now=1.01)
    assert r.valid
    assert np.linalg.norm(r.translation - T[:3, 3]) < 1e-3          # < 1 mm at 30 cm (synthetic)
    dp = DesiredPose(S.facing_pose(0, 0, 0.25), 0.05, 'DICT_4X4_50', 0, 'manual')
    out = draw_pose(img, f, st, r, MODEL, cam.K, cam.D, dp, {'rate_hz': 60, 'processing_ms': 2, 'age_ms': 30})
    assert out.shape == (480, 640, 3)
    row = records.row(r, st.detection.keypoints, 0.002)
    assert row['valid'] == '1' and row['tz'] and row['c3_v'] and set(row) == set(records.FIELDS)
