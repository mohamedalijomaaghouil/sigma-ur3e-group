import numpy as np
import pytest

from ur3e_perception.core import geometry2d as g
from ur3e_perception.core import synthetic as S


def test_diagonal_intersection_of_square_is_its_centre():
    sq = np.array([[0, 0], [2, 0], [2, 2], [0, 2]], float)
    assert np.allclose(g.diagonal_intersection(sq), [1, 1])


@pytest.mark.parametrize('tilt', [0.0, 0.4, 0.9, 1.2])
def test_diagonal_intersection_is_projected_centre_under_perspective(tilt):
    """Projective invariance: intersection of projected diagonals = projection of the centre,
    while the mean of the projected corners is not (for a tilted square)."""
    cam = S.PinholeCamera.centered(640, 480, 600.0)
    T = S.facing_pose(0.03, -0.02, 0.3, tilt_x=tilt, tilt_y=0.3 * tilt, inplane=0.7)
    corners = S.project(cam.K, T, S.marker_corners_3d(0.05))
    centre = S.project(cam.K, T, np.zeros((1, 3)))[0]
    assert np.allclose(g.diagonal_intersection(corners), centre, atol=1e-9)
    if tilt > 0.3:
        assert np.linalg.norm(corners.mean(0) - centre) > 0.05


def test_degenerate_diagonals_raise():
    with pytest.raises(ValueError):
        g.diagonal_intersection([[0, 0], [1, 0], [2, 0], [3, 0]])


def test_area_sign_and_value():
    cw_on_screen = np.array([[0, 0], [3, 0], [3, 2], [0, 2]], float)  # v down
    assert g.signed_area(cw_on_screen) == pytest.approx(6.0)
    assert g.signed_area(cw_on_screen[::-1]) == pytest.approx(-6.0)
    assert g.polygon_area(cw_on_screen[::-1]) == pytest.approx(6.0)


def test_convexity_bbox_sides():
    sq = np.array([[0, 0], [2, 0], [2, 2], [0, 2]], float)
    assert g.is_convex(sq)
    assert not g.is_convex([[0, 0], [2, 0], [0.5, 0.5], [0, 2]])
    assert np.allclose(g.bounding_box(sq), [0, 0, 2, 2])
    assert np.allclose(g.side_lengths(sq), 2)


def test_as_points_validation():
    with pytest.raises(ValueError):
        g.as_points([[0, 0], [1, 1]], n=4)
    with pytest.raises(ValueError):
        g.as_points([[0, np.nan]])
