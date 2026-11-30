import numpy as np
import pytest

from ur3e_perception.core import synthetic as S
from ur3e_perception.core.aruco import ArucoConfig, ArucoMarkerDetector, opencv_aruco_api
from ur3e_perception.core.detection import ARUCO_CORNER_NAMES, TargetMonitor, TargetStatus
from ur3e_perception.core.geometry2d import is_convex, signed_area
from ur3e_perception.core.visualization import draw_frame

CAM = S.PinholeCamera.centered(640, 480, 600.0)  # synthetic camera


def render(*markers, **kw):
    return S.render(CAM, markers, **kw)


def test_api_detected():
    assert opencv_aruco_api() in ('detector', 'legacy')


def test_config_validation_and_from_dict():
    assert ArucoConfig.from_dict({'target_id': 3}).target_id == 3
    with pytest.raises(ValueError):
        ArucoConfig(dictionary='DICT_NOPE')
    with pytest.raises(ValueError):
        ArucoConfig(corner_refinement='magic')
    with pytest.raises(ValueError):
        ArucoConfig.from_dict({'marker_size': 0.05})   # no size in detection


def test_renderer_ground_truth_fronto_parallel():
    """Analytic check of the renderer: corners at c ± f·L/(2Z), edge between two pixels."""
    img, gt = render(S.SyntheticMarker(0, 0.1, S.facing_pose(0, 0, 0.4)), texture_seed=None)
    half = 600.0 * 0.05 / 0.4
    c = (639 / 2.0, 479 / 2.0)
    assert np.allclose(gt[0].corners[0], [c[0] - half, c[1] - half])
    assert np.allclose(gt[0].corners[2], [c[0] + half, c[1] + half])
    u = int(np.floor(gt[0].corners[0, 0]))           # 244.5 → pixel 244 white, 245 black
    v = int(gt[0].corners[0, 1]) + 5
    assert img[v, u] > 200 and img[v, u + 1] < 50


@pytest.mark.parametrize('refinement', ['none', 'subpix', 'contour', 'apriltag'])
def test_detects_with_every_refinement(refinement):
    T = S.facing_pose(0.02, -0.01, 0.35, tilt_x=0.4, inplane=0.5)
    img, gt = render(S.SyntheticMarker(0, 0.05, T))
    f = ArucoMarkerDetector(ArucoConfig(corner_refinement=refinement)).detect(img, stamp=1.0, frame_id='cam')
    assert [d.instance_id for d in f.detections] == [0]
    err = S.corner_errors(f.detections[0].keypoints, gt[0].corners)
    assert err.max() < 1.5
    assert f.stamp == 1.0 and f.frame_id == 'cam' and f.image_size == (640, 480)
    assert f.processing_time_s > 0


def test_subpix_accuracy_and_outputs():
    T = S.facing_pose(0.0, 0.0, 0.3, tilt_x=0.3, tilt_y=-0.2, inplane=0.2)
    img, gt = render(S.SyntheticMarker(0, 0.05, T))
    d = ArucoMarkerDetector().detect(img).detections[0]
    assert np.sqrt(np.mean(S.corner_errors(d.keypoints, gt[0].corners) ** 2)) < 0.5
    assert np.linalg.norm(d.center - gt[0].center) < 0.2
    assert d.keypoint_names == ARUCO_CORNER_NAMES
    assert is_convex(d.contour) and signed_area(d.keypoints) > 0   # clockwise on screen
    assert d.area_px == pytest.approx(abs(signed_area(gt[0].corners)), rel=0.02)
    assert d.bbox[0] <= d.keypoints[:, 0].min() and d.bbox[3] >= d.keypoints[:, 1].max()


@pytest.mark.parametrize('inplane_deg', [0, 90, 180, 270, 33])
def test_corner_order_follows_the_marker(inplane_deg):
    T = S.facing_pose(0, 0, 0.3, inplane=np.deg2rad(inplane_deg))
    img, gt = render(S.SyntheticMarker(0, 0.05, T))
    d = ArucoMarkerDetector().detect(img).detections[0]
    assert S.corner_errors(d.keypoints, gt[0].corners).max() < 1.0


def test_bgr_input_equals_gray_input():
    img, _ = render(S.SyntheticMarker(0, 0.05, S.facing_pose(0, 0, 0.3)))
    det = ArucoMarkerDetector()
    a = det.detect(img).detections[0].keypoints
    b = det.detect(np.dstack([img] * 3)).detections[0].keypoints
    assert np.allclose(a, b)


def test_multiple_markers_and_duplicates():
    ms = [S.SyntheticMarker(i, 0.04, S.facing_pose(x, 0.0, 0.4))
          for i, x in [(0, -0.1), (1, 0.0), (2, 0.1)]]
    img, gt = render(*ms)
    f = ArucoMarkerDetector().detect(img)
    assert sorted(d.instance_id for d in f.detections) == [0, 1, 2]
    assert TargetMonitor('aruco_marker', 1).update(f).detection.instance_id == 1
    dup = [S.SyntheticMarker(0, 0.04, S.facing_pose(x, 0.0, 0.4)) for x in (-0.08, 0.08)]
    f = ArucoMarkerDetector().detect(render(*dup)[0])
    s = TargetMonitor('aruco_marker', 0).update(f)
    assert s.status is TargetStatus.AMBIGUOUS and s.detection is None


def test_other_dictionary_is_not_detected():
    img, _ = render(S.SyntheticMarker(0, 0.05, S.facing_pose(0, 0, 0.3), dictionary='DICT_6X6_250'))
    assert ArucoMarkerDetector().detect(img).detections == []


def test_empty_image_gives_no_detection():
    f = ArucoMarkerDetector().detect(np.full((480, 640), 128, np.uint8))
    assert f.detections == []
    assert TargetMonitor('aruco_marker', 0).update(f).detection is None


def test_target_id_is_configurable():
    img, _ = render(S.SyntheticMarker(7, 0.05, S.facing_pose(0, 0, 0.3)))
    f = ArucoMarkerDetector(ArucoConfig(target_id=7)).detect(img)
    assert TargetMonitor('aruco_marker', 7).update(f).status is TargetStatus.DETECTED
    assert TargetMonitor('aruco_marker', 0).update(f).status is TargetStatus.NOT_FOUND


def test_visualization_shapes():
    img, _ = render(S.SyntheticMarker(0, 0.05, S.facing_pose(0, 0, 0.3)))
    f = ArucoMarkerDetector().detect(img)
    s = TargetMonitor('aruco_marker', 0).update(f)
    out = draw_frame(img, f, s, 0)
    assert out.shape == (480, 640, 3) and out.dtype == np.uint8
    assert not np.array_equal(out[..., 0], img)
