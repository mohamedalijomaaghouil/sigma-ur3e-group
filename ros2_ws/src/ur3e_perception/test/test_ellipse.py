"""Ellipse convention, conversions, conics and comparison metrics; Detection rim fields."""
import math

import cv2
import numpy as np
import pytest

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.detection import Detection


def test_normalize_convention():
    e = E.normalize(10, 20, 3, 7, 0.2)                          # b > a -> swap, rotate by pi/2
    assert e[2] == 7 and e[3] == 3 and e[4] == pytest.approx(0.2 + math.pi / 2)
    assert 0 <= E.normalize(0, 0, 5, 2, -0.3)[4] < math.pi
    with pytest.raises(ValueError):
        E.normalize(0, 0, 5, 0, 0)


def test_opencv_and_edcircles_conversions():
    img = np.zeros((300, 300), np.uint8)
    cv2.ellipse(img, (150, 140), (80, 35), 25, 0, 360, 255, 1)
    pts = np.column_stack(np.nonzero(img)[::-1]).astype(np.float32)
    e = E.from_rotated_rect(cv2.fitEllipseDirect(pts))
    assert np.allclose(e[:4], [150, 140, 80, 35], atol=0.6) and E.angle_diff(e[4], math.radians(25)) < 0.01
    assert np.allclose(E.from_rotated_rect(E.to_rotated_rect(e)), e)
    assert np.allclose(E.from_edcircles([10, 20, 0, 30, 12, 100]), [10, 20, 30, 12, math.radians(100)])
    assert np.allclose(E.from_edcircles([10, 20, 7, 0, 0, 0])[:4], [10, 20, 7, 7])


def test_conic_roundtrip_and_sign_invariance():
    e = np.array([320.5, 210.2, 60.0, 22.0, 2.7])
    C = E.conic(e)
    pts = E.sample(e, 50)
    hom = np.c_[pts, np.ones(len(pts))]
    assert np.allclose(np.einsum('ij,jk,ik->i', hom, C, hom), 0, atol=1e-9)
    for s in (1.0, -3.5, 1e-4):
        assert np.allclose(E.from_conic(s * C), e)


def test_compare_iou_and_orientation_for_near_circles():
    e = np.array([100.0, 100, 40, 20, 0.3])
    assert E.iou(e, e) == pytest.approx(1.0, abs=1e-3)
    err = E.compare(e + [2, 0, 1, -1, 0.05], e)
    assert err.center_px == pytest.approx(2) and err.a_px == pytest.approx(1) and err.orientation_rad == pytest.approx(0.05)
    circ = np.array([100.0, 100, 30, 29, 0.0])                   # nearly circular reference: orientation undefined
    assert E.compare(circ + [0, 0, 0, 0, 1.2], circ).orientation_rad is None
    assert E.angle_diff(0.05, math.pi - 0.05) == pytest.approx(0.1)
    assert not E.matches(np.array([140.0, 100, 40, 20, 0.3]), e)


def test_edge_support_and_gap():
    edges = np.zeros((200, 200), np.uint8)
    e = np.array([100.0, 100, 60, 40, 0.0])
    cv2.ellipse(edges, (100, 100), (60, 40), 0, 0, 180, 255, 1)  # half the rim
    dist = cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)
    frac, gap = E.edge_support(e, dist)
    assert 0.45 < frac < 0.56 and gap == pytest.approx(math.pi, abs=0.2)   # tolerance extends the arc ends slightly


def test_detection_rim_fields_validate():
    d = Detection(method='classical', label='cap', rim_ellipse=np.array([1.0, 2, 5, 3, 0.1]), rim_score=0.7, rim_valid=True,
                  rim_points=np.zeros((10, 2)), bottle_axis=np.array([0.0, 1.0]))
    assert d.center is None and d.mask is None                    # region fields untouched by a rim-only detector
    for bad in (dict(rim_ellipse=np.array([0, 0, 3, 5, 0.0])), dict(rim_ellipse=np.array([0, 0, 5, 3, 4.0])),
                dict(rim_points=np.zeros(4)), dict(rim_score=1.5)):
        with pytest.raises(ValueError):
            Detection(method='classical', label='cap', **bad)
