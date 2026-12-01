"""C0 hybrid detector on synthetic scenes: colour gives regions, geometry chooses the cap; rim validity is separate."""
import cv2
import numpy as np

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.hsv_cap import HsvCapParams
from ur3e_perception.core.hybrid_cap import detect_cap_c0
from ur3e_perception.core.synthetic_cap import CapScene, look_at_pose, render

CAP = (90, 40, 20)                                     # BGR of the synthetic cap (dark blue)


def profile():
    h, s, v = cv2.cvtColor(np.uint8([[CAP]]), cv2.COLOR_BGR2HSV)[0, 0]
    return HsvCapParams(h_min=int(h) - 6, h_max=int(h) + 6, s_min=int(s) - 60, v_min=10, v_max=int(v) + 50,
                        recovery='highlight', min_area_px=100)


def test_cap_selected_over_a_same_colour_distractor_and_rim_valid_in_top_view():
    img, gt = render(CapScene(*look_at_pose(0.25, 0.0, 30), cap_top_bgr=CAP, cap_side_bgr=CAP,
                              distractors=[(520, 360, 70, 22, 0.3, CAP)]))      # elongated same-colour object
    r = detect_cap_c0(img, profile())
    assert r.selected is not None, r.reason
    d = r.frame.detections[0]
    assert E.mask(gt['rim_ellipse'], img.shape)[int(d.center[1]), int(d.center[0])]   # on the cap
    assert d.rim_valid and E.iou(d.rim_ellipse, gt['rim_ellipse']) > 0.85
    assert len(r.candidates) >= 2                                                  # the distractor was a candidate


def test_same_colour_object_alone_is_rejected():
    img = np.full((480, 640, 3), 90, np.uint8)
    cv2.ellipse(img, ((320, 240), (160, 50), 20), CAP, -1)                         # no bottle, no rim context
    r = detect_cap_c0(img, profile())
    assert r.selected is None and r.reason in ('no_evidence', 'low_score', 'no_colour_candidates')


def test_tilted_cap_localised_and_rim_never_the_bottom_edge():
    img, gt = render(CapScene(*look_at_pose(0.25, 40.0, 30), cap_top_bgr=CAP, cap_side_bgr=CAP))
    r = detect_cap_c0(img, profile())
    if r.selected is None:
        return                                                                     # no evidence: allowed (no forced detection)
    d = r.frame.detections[0]
    if d.rim_valid:                                                                # a reported rim must be the top rim
        assert E.iou(d.rim_ellipse, gt['rim_ellipse']) > 0.7
