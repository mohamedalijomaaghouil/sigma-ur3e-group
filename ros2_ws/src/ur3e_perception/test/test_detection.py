import numpy as np
import pytest

from ur3e_perception.core.detection import (
    Detection, DetectionFrame, TargetMonitor, TargetStatus, select_target,
)


def det(i, label='aruco_marker'):
    k = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float) + i
    return Detection('aruco', label, instance_id=i, keypoints=k, center=k.mean(0))


def frame(stamp, *dets):
    return DetectionFrame(stamp, 'cam', (640, 480), 'aruco', list(dets))


def test_optional_fields_and_require():
    d = Detection('dl', 'cap', score=0.9, bbox=np.array([0, 0, 10, 10.0]))
    d.require('bbox')
    with pytest.raises(ValueError, match='keypoints'):
        d.require('keypoints', 'bbox')


def test_field_validation():
    with pytest.raises(ValueError):
        Detection('x', 'y', keypoints=np.zeros((4, 3)))
    with pytest.raises(ValueError):
        Detection('x', 'y', keypoints=np.zeros((4, 2)), keypoint_names=('a',))
    with pytest.raises(ValueError):
        Detection('x', 'y', score=1.5)


def test_select_target_cases():
    assert select_target(frame(0.0), 'aruco_marker', 0).status is TargetStatus.NOT_FOUND
    r = select_target(frame(0.0, det(1), det(0)), 'aruco_marker', 0)
    assert r.status is TargetStatus.DETECTED and r.detection.instance_id == 0
    r = select_target(frame(0.0, det(0), det(0)), 'aruco_marker', 0)
    assert r.status is TargetStatus.AMBIGUOUS and r.detection is None and r.count == 2
    assert select_target(frame(0.0, det(0, 'cap')), 'aruco_marker', 0).status is TargetStatus.NOT_FOUND


def test_monitor_never_reuses_a_detection():
    m = TargetMonitor('aruco_marker', 0, lost_after_frames=3)
    s = m.update(frame(0.0))
    assert s.lost and s.detection is None          # never seen: lost from the start
    s = m.update(frame(0.1, det(0)))
    assert s.status is TargetStatus.DETECTED and s.recovered
    for k, t in enumerate([0.2, 0.3, 0.4], start=1):
        s = m.update(frame(t))
        assert s.detection is None and s.consecutive_misses == k
        assert s.last_seen_stamp == 0.1
        assert s.lost == (k >= 3)
    s = m.update(frame(0.5, det(0)))
    assert s.recovered and s.consecutive_misses == 0 and s.detection is not None


def test_monitor_short_dropout_is_not_lost_nor_recovered():
    m = TargetMonitor('aruco_marker', 0, lost_after_frames=2)
    m.update(frame(0.0, det(0)))
    s = m.update(frame(0.1))
    assert not s.lost and s.detection is None
    s = m.update(frame(0.2, det(0)))
    assert not s.recovered


def test_monitor_rejects_out_of_order_frames():
    m = TargetMonitor('aruco_marker', 0)
    m.update(frame(1.0, det(0)))
    with pytest.raises(ValueError):
        m.update(frame(0.5, det(0)))
