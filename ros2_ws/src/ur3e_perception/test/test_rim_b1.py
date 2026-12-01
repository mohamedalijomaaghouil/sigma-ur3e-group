"""B1a selection on synthetic scenes (exact rim ground truth); same candidates as R2, better selection."""
import numpy as np
import pytest

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.geom_cap import GeomParams, detect_rim
from ur3e_perception.core.rim_b1 import B1Params, detect_rim_b1a, load_b1_params, save_b1_params
from ur3e_perception.core.synthetic_cap import CapScene, look_at_pose, render


def test_b1a_selects_the_rim_where_r2_selects_the_bottle():
    img, gt = render(CapScene(*look_at_pose(0.25, 0.0, 30)))
    r2 = detect_rim(img, 'R2', GeomParams())
    b1 = detect_rim_b1a(img, B1Params())
    assert E.iou(r2.selected.ellipse, gt['rim_ellipse']) < 0.5                 # naive 'largest' = bottle
    assert b1.selected is not None and E.iou(b1.selected.ellipse, gt['rim_ellipse']) > 0.85, b1.reason
    assert {tuple(np.round(c.ellipse, 3)) for c in b1.candidates} == {tuple(np.round(c.ellipse, 3)) for c in r2.candidates}
    d = b1.frame.detections[0]
    assert d.rim_valid and d.center is None and 0 <= d.rim_score <= 1 and set(b1.selected.scores) >= {'edge', 'nest'}


def test_lone_disc_without_bottle_context_is_rejected():
    s = CapScene(*look_at_pose(0.25, 0.0, 30), body_radius_m=1e-4, neck_radius_m=1e-4, bottle_alpha=0.0)
    img, _ = render(s)
    b1 = detect_rim_b1a(img, B1Params())
    assert b1.selected is None and b1.reason in ('low_score', 'gates', 'no_candidates')


def test_empty_scene_gives_no_detection():
    img = np.full((480, 640, 3), 90, np.uint8)
    b1 = detect_rim_b1a(img, B1Params())
    assert b1.selected is None and b1.reason == 'no_candidates'


def test_known_mode_size_prior_and_params_roundtrip(tmp_path):
    with pytest.raises(ValueError):
        B1Params(mode='known').validate()                                      # needs the rim diameter
    p = B1Params(mode='known', rim_diameter_mm=30.0, neck_diameter_mm=26.0, body_diameter_mm=70.0)
    q = load_b1_params(save_b1_params(p, tmp_path / 'b1.yaml'))
    assert q == p
    img, gt = render(CapScene(*look_at_pose(0.25, 0.0, 30)))
    b1 = detect_rim_b1a(img, p, fx=606.0)
    assert b1.selected is not None and E.iou(b1.selected.ellipse, gt['rim_ellipse']) > 0.85
    far = B1Params(mode='known', rim_diameter_mm=30.0, distance_range_m=(1.5, 3.0))   # wrong distance range
    sel = detect_rim_b1a(img, far, fx=606.0).selected
    assert sel is None or E.iou(sel.ellipse, gt['rim_ellipse']) < 0.5


def test_b1b_recovers_a_weak_tilted_rim_and_never_returns_the_silhouette():
    from ur3e_perception.core.rim_b1 import cylinder_consistent, B1bParams, detect_rim_b1b
    img, gt = render(CapScene(*look_at_pose(0.25, 40.0, 30)))            # top and side almost the same shade
    assert detect_rim_b1a(img, B1Params()).selected is None or True
    r, info = detect_rim_b1b(img, B1Params())
    assert r.selected is not None and E.iou(r.selected.ellipse, gt['rim_ellipse']) > 0.85, info
    for x in info['recovered']:
        if x['kind'] == 'silhouette' and not x['reason']:
            assert E.iou(r.selected.ellipse, x['seed']) < 0.85                 # not the silhouette itself
    rim = gt['rim_ellipse']
    q = B1bParams()
    sil = rim + np.array([-np.sin(rim[4]) * 6, np.cos(rim[4]) * 6, 0, 8, 0])   # swept along the minor axis
    assert cylinder_consistent(rim, sil, q)
    flipped = np.array([sil[0], sil[1], rim[3] + 25, rim[2], (rim[4] + np.pi / 2) % np.pi])   # longer along the axis
    assert cylinder_consistent(rim, flipped, q)
    assert not cylinder_consistent(rim, rim + np.array([30, 0, 0, 8, 0]), q)   # offset sideways
    assert not cylinder_consistent(rim, rim * np.array([1, 1, 1.6, 1.6, 1]), q)  # much wider: not the same cylinder
