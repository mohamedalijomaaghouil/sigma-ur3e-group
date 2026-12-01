"""Synthetic cap renderer: exact rim conic, top-face edges agree with it, perspective centre offset, occlusion."""
import math

import cv2
import numpy as np
import pytest

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.synthetic_cap import CapScene, _circle, _project, look_at_pose, render


@pytest.mark.parametrize('tilt', [0.0, 30.0, 55.0])
def test_exact_rim_conic_matches_projected_circle(tilt):
    R, t = look_at_pose(0.30, tilt, 20.0)
    s = CapScene(R, t)
    img, gt = render(s)
    pts = _project(s, _circle(s.rim_radius_m, 0.0, 64))
    hom = np.c_[pts, np.ones(len(pts))]
    C = E.conic(gt['rim_ellipse'])
    assert np.abs(np.einsum('ij,jk,ik->i', hom, C, hom)).max() < 1e-6
    a_expected = 606 * s.rim_radius_m / 0.30
    assert gt['rim_ellipse'][2] == pytest.approx(a_expected, rel=0.05)
    assert gt['rim_ellipse'][3] / gt['rim_ellipse'][2] == pytest.approx(math.cos(math.radians(tilt)), abs=0.05)


def test_top_face_boundary_fits_the_ground_truth():
    R, t = look_at_pose(0.30, 35.0, 40.0)
    s = CapScene(R, t, noise_sigma=0, blur_sigma=0, knurl=False, cap_side_bgr=(30, 200, 30), cap_top_bgr=(200, 30, 30))
    img, gt = render(s)
    top = cv2.inRange(img, (150, 0, 0), (255, 80, 80))           # top-face colour only (test fixture)
    cs, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    fit = E.from_rotated_rect(cv2.fitEllipseDirect(max(cs, key=cv2.contourArea).astype(np.float32)))
    err = E.compare(fit, gt['rim_ellipse'])
    assert err.center_px < 0.6 and abs(err.a_px) < 0.8 and abs(err.b_px) < 0.8 and err.iou > 0.97


def test_perspective_centre_offset_and_occlusion():
    R, t = look_at_pose(0.20, 50.0, 0.0)
    _, gt = render(CapScene(R, t))
    assert 0.05 < gt['ellipse_centre_offset_px'] < 3.0                  # small but non-zero under perspective
    _, gt0 = render(CapScene(*look_at_pose(0.30, 0.0, 0.0)))
    assert gt0['ellipse_centre_offset_px'] < 1e-6                         # frontal: centres coincide
    e = gt['rim_ellipse']
    occ = np.array([[e[0], 0], [640, 0], [640, 480], [e[0], 480]], float)   # right half of the image
    _, gt2 = render(CapScene(R, t, occluder=occ))
    assert 0.35 < gt2['rim_visible_frac'] < 0.65
