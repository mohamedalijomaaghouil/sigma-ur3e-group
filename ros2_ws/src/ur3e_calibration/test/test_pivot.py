"""Pivot calibration on synthetic data with known tool points (all values synthetic)."""
import numpy as np
import pytest

from ur3e_calibration.core.pivot import (compare_with_tcp, leave_one_out_errors, pivot_calibration,
                                         rms, rotation_spread_deg, tool_point_in_base, tool_point_spread)
from ur3e_calibration.core.pivot_synthetic import synthetic_pivot_poses
from ur3e_calibration.core.rotations import rotvec_to_matrix

TIP = np.array([0.004, -0.003, 0.175])      # synthetic tool point in tool0, m
PIVOT = np.array([0.30, -0.20, 0.05])       # synthetic divot in base, m


def test_exact_recovery_without_noise():
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=8, seed=1)
    r = pivot_calibration(R, t)
    assert np.allclose(r.p_tool0_tip, TIP, atol=1e-9)
    assert np.allclose(r.p_base_pivot, PIVOT, atol=1e-9)
    assert r.rmse < 1e-9
    assert r.warnings == []
    assert np.allclose(tool_point_in_base(R, t, r.p_tool0_tip), PIVOT, atol=1e-9)


@pytest.mark.parametrize('seed', range(5))
def test_noisy_recovery_and_uncertainty(seed):
    # 0.1 mm position noise, 0.02 deg orientation noise, 0.1 mm divot play (synthetic assumptions)
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=20, max_tilt_deg=30, sigma_t=1e-4,
                                 sigma_r_deg=0.02, sigma_pivot=1e-4, seed=seed)
    r = pivot_calibration(R, t)
    err = np.linalg.norm(r.p_tool0_tip - TIP)
    assert err < 1.0e-3                                  # well under 1 mm
    assert 0.5e-4 < r.rmse < 5e-4                        # residuals of the order of the noise
    assert err < 5 * np.linalg.norm(r.std_tool0_tip)     # uncertainty is not wildly optimistic


def test_error_grows_when_tilts_shrink():
    errs = []
    for tilt in (40, 10):
        e = [np.linalg.norm(pivot_calibration(*synthetic_pivot_poses(
            TIP, PIVOT, n_poses=12, max_tilt_deg=tilt, sigma_t=1e-4, seed=s)).p_tool0_tip - TIP) for s in range(10)]
        errs.append(np.mean(e))
    assert errs[1] > 2 * errs[0]


def test_single_rotation_axis_is_rejected():
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=8, max_spin_deg=0.0, tilt_axes=[[1, 0, 0]], seed=2)
    with pytest.raises(ValueError, match='rank'):
        pivot_calibration(R, t)


def test_small_spread_gives_warnings():
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=8, max_tilt_deg=3, max_spin_deg=3, seed=3)
    r = pivot_calibration(R, t)
    assert any('condition' in w for w in r.warnings)
    assert any('spread' in w for w in r.warnings)


def test_too_few_poses():
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=3, seed=4)
    with pytest.raises(ValueError, match='at least'):
        pivot_calibration(R, t)


def test_bad_shapes():
    with pytest.raises(ValueError):
        pivot_calibration(np.zeros((5, 3)), np.zeros((5, 3)))


def test_leave_one_out_detects_outlier():
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=12, sigma_t=5e-5, seed=5)
    t[4] += [0.003, 0.0, 0.0]                            # one pose recorded with the tip out of the divot
    loo = leave_one_out_errors(R, t)
    assert np.argmax(loo) == 4
    assert loo[4] > 3 * np.median(loo)


def test_leave_one_out_skips_unsolvable_folds():
    # 4 poses = minimum: every fold has 3 poses left (< min_poses) -> all skipped, no exception.
    R, t = synthetic_pivot_poses(TIP, PIVOT, n_poses=4, seed=8)
    loo = leave_one_out_errors(R, t)
    assert loo.shape == (4,) and np.all(np.isnan(loo)) and np.isnan(rms(loo))
    # One pose is the only one with a second rotation axis: removing it makes the fold rank deficient.
    Rx, tx = synthetic_pivot_poses(TIP, PIVOT, n_poses=6, tilt_axes=[[1, 0, 0]], max_spin_deg=0.0, seed=9)
    Ry, ty = synthetic_pivot_poses(TIP, PIVOT, n_poses=1, tilt_axes=[[0, 1, 0]], max_spin_deg=0.0, seed=10)
    loo = leave_one_out_errors(np.concatenate([Rx, Ry]), np.concatenate([tx, ty]))
    assert np.isnan(loo[-1]) and np.all(np.isfinite(loo[:-1]))
    assert np.isfinite(rms(loo))


def test_spread_ranks_candidates_on_independent_poses():
    # Same tool, other divot: the true tool point stays put, a point 2 mm off does not.
    R, t = synthetic_pivot_poses(TIP, [0.1, 0.25, 0.02], n_poses=10, sigma_t=5e-5, seed=6)
    good = tool_point_spread(R, t, TIP)
    bad = tool_point_spread(R, t, TIP + [0.002, 0.0, 0.0])
    assert good['rms'] < 2e-4 < bad['rms']


def test_rotation_spread():
    R = np.array([np.eye(3), rotvec_to_matrix([0, 0, np.radians(30)]), rotvec_to_matrix([np.radians(-20), 0, 0])])
    assert rotation_spread_deg(R) > 30.0             # the two non-identity rotations differ by more
    assert rotation_spread_deg(R[:2]) == pytest.approx(30.0)


# ---------------------------------------------------------------- comparison with a reference TCP

R_TCP = rotvec_to_matrix([0.0, 0.0, np.radians(90)])   # synthetic default TCP orientation
T_TCP = np.array([0.0, 0.0, 0.170])                    # synthetic default TCP position


def test_compare_same_point_without_pointer():
    c = compare_with_tcp(T_TCP, R_TCP, T_TCP, np.zeros(3))
    assert c['delta_norm'] == pytest.approx(0.0)
    assert np.allclose(c['tcp_position_from_pivot'], T_TCP)


def test_compare_with_pointer_offset():
    pointer_tcp = np.array([0.0, 0.0, 0.020])          # pointer tip 20 mm beyond the TCP, along TCP z
    tip_tool0 = T_TCP + R_TCP @ pointer_tcp + R_TCP @ [0.001, 0.0, 0.0]   # pivoted point 1 mm off along TCP x
    c = compare_with_tcp(tip_tool0, R_TCP, T_TCP, pointer_tcp)
    assert c['delta_norm'] == pytest.approx(0.001)
    assert np.allclose(c['delta_tcp'], [0.001, 0.0, 0.0])
    assert np.allclose(c['tcp_position_from_pivot'], T_TCP + R_TCP @ [0.001, 0.0, 0.0])


def test_end_to_end_recovers_known_offset_from_default():
    true_tcp = T_TCP + np.array([0.0005, -0.0008, 0.0015])   # "manufacturer" TCP is off by a known amount
    pointer_tcp = np.array([0.0, 0.0, 0.010])
    true_tip = true_tcp + R_TCP @ pointer_tcp
    R, t = synthetic_pivot_poses(true_tip, PIVOT, n_poses=15, sigma_t=2e-5, seed=7)
    r = pivot_calibration(R, t)
    c = compare_with_tcp(r.p_tool0_tip, R_TCP, T_TCP, pointer_tcp)
    assert np.allclose(c['delta_tool0'], true_tcp - T_TCP, atol=1e-4)
    assert np.allclose(c['tcp_position_from_pivot'], true_tcp, atol=1e-4)
