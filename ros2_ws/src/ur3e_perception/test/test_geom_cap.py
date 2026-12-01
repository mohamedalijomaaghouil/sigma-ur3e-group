"""Geometric rim baselines on synthetic caps with exact ground truth (no colour thresholds anywhere)."""
import numpy as np
import pytest

from ur3e_perception.core import ellipse as E
from ur3e_perception.core.geom_cap import GeomParams, detect_rim, load_geom_params, save_geom_params
from ur3e_perception.core.synthetic_cap import CapScene, look_at_pose, render


def scene(tilt, **kw):
    return render(CapScene(*look_at_pose(0.25, tilt, 30), **kw))


@pytest.mark.parametrize('method,tilt,kw', [('B0', 0.0, {}), ('R2', 0.0, {}),
                                            ('B0', 35.0, dict(cap_top_bgr=(150, 90, 60)))])
def test_rim_is_among_candidates(method, tilt, kw):
    """What the baselines are expected to do. Known limit (not asserted): tilted caps whose top and side have similar
    shading, or steep tilts, give silhouette-like candidates instead of the rim (B1's job)."""
    img, gt = scene(tilt, **kw)
    r = detect_rim(img, method, GeomParams())
    best = max((E.iou(c.ellipse, gt['rim_ellipse']) for c in r.candidates), default=0.0)
    assert best > 0.85, f'{method} best candidate IoU {best:.2f}'
    assert r.frame.method == f'classical_geom_{method}' and r.frame.processing_time_s > 0


def test_hough_finds_the_frontal_rim_and_outputs_rim_fields_only():
    img, gt = scene(0.0)
    r = detect_rim(img, 'R1', GeomParams())
    best = max(r.candidates, key=lambda c: E.iou(c.ellipse, gt['rim_ellipse']))
    assert E.iou(best.ellipse, gt['rim_ellipse']) > 0.85
    for d in r.frame.detections:
        assert d.center is None and d.mask is None and d.contour is None      # region semantics untouched
        assert d.rim_ellipse is not None and d.rim_points is not None and 0 <= d.rim_score <= 1


def test_b0_accuracy_on_a_clean_frontal_rim():
    img, gt = scene(0.0, knurl=False)
    r = detect_rim(img, 'B0', GeomParams())
    assert r.selected is not None
    best = max(r.candidates, key=lambda c: E.iou(c.ellipse, gt['rim_ellipse']))
    err = E.compare(best.ellipse, gt['rim_ellipse'])
    assert err.center_px < 1.0 and abs(err.a_px) < 1.5 and err.iou > 0.9


def test_params_roundtrip(tmp_path):
    p = GeomParams(min_support=0.6)
    assert load_geom_params(save_geom_params(p, tmp_path / 'g.yaml')) == p
    assert load_geom_params(None) == GeomParams()
