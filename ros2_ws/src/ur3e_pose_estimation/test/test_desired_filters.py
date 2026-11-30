import numpy as np
import pytest
import yaml
from helpers import SIDE

from ur3e_geometry.transforms import angle_between, make_transform, rotvec_to_matrix
from ur3e_perception.core import synthetic as S
from ur3e_pose_estimation.core import desired as DP
from ur3e_pose_estimation.core.filters import make_filter

T_DES = S.facing_pose(0.0, 0.0, 0.25, tilt_x=0.2)


def manual(kind, T):
    from ur3e_geometry.transforms import transform_to_tq, invert_transform
    t, q = transform_to_tq(T if kind == 'marker_in_camera' else invert_transform(T))
    return {'target': {'dictionary': 'DICT_4X4_50', 'marker_id': 0, 'marker_side_m': SIDE},
            'manual': {'expressed_as': kind, 'translation_m': t.tolist(), 'quaternion_xyzw': q.tolist()}}


def test_manual_both_expressions_give_same_pose():
    a = DP.from_dict(manual('marker_in_camera', T_DES))
    b = DP.from_dict(manual('camera_in_marker', T_DES))
    assert np.allclose(a.T_camdes_marker, T_DES) and np.allclose(b.T_camdes_marker, T_DES)


def test_manual_rejects_bad_specs():
    d = manual('marker_in_camera', T_DES)
    d['manual']['expressed_as'] = 'whatever'
    with pytest.raises(ValueError):
        DP.from_dict(d)
    behind = manual('marker_in_camera', S.facing_pose(0, 0, 0.25))
    behind['manual']['translation_m'][2] = -0.1
    with pytest.raises(ValueError):
        DP.from_dict(behind)


def test_save_load_roundtrip_and_safety(tmp_path):
    dp = DP.from_dict(manual('marker_in_camera', T_DES))
    p = dp.save(tmp_path / 'desired.yaml')
    with pytest.raises(FileExistsError):
        dp.save(p)
    back = DP.load(p, SIDE, 'DICT_4X4_50', 0)
    assert np.allclose(back.T_camdes_marker, T_DES, atol=1e-9)
    data = yaml.safe_load(p.read_text())
    assert data['schema'] == DP.SCHEMA and 'conventions' in data and 'T_marker_camdes' in data
    with pytest.raises(ValueError, match='marker'):
        DP.load(p, 0.08, 'DICT_4X4_50', 0)
    with pytest.raises(ValueError):
        DP.load(p, SIDE, 'DICT_4X4_50', 3)


def test_pose_difference_zero_at_goal():
    _, dt, dr = DP.pose_difference(T_DES, T_DES)
    assert dt < 1e-12 and dr < 1e-6
    T = T_DES.copy()
    T[2, 3] += 0.05
    _, dt, _ = DP.pose_difference(T, T_DES)
    assert dt == pytest.approx(0.05)


def test_teach_averages_stable_samples():
    rng = np.random.default_rng(0)
    s = DP.TeachSession(n_samples=50)
    for k in range(50):
        T = make_transform(T_DES[:3, :3] @ rotvec_to_matrix(rng.normal(0, 0.001, 3)),
                           T_DES[:3, 3] + rng.normal(0, 0.0003, 3))
        s.add(T, 1.0 + k / 60)
    dp = s.result(SIDE, 'DICT_4X4_50', 0, {'source': 'test'})
    assert dp.method == 'teach' and dp.teach['samples'] == 50
    assert np.linalg.norm(dp.T_camdes_marker[:3, 3] - T_DES[:3, 3]) < 2e-4
    assert np.degrees(angle_between(dp.T_camdes_marker[:3, :3], T_DES[:3, :3])) < 0.05


def test_teach_restarts_on_invalid_or_gap_and_rejects_motion():
    s = DP.TeachSession(n_samples=8, max_gap_s=0.1)
    for k in range(3):
        s.add(T_DES, k * 0.02)
    s.add(None, 0.1)
    assert len(s.samples) == 0 and s.restarts == 1
    s.add(T_DES, 0.2)
    s.add(T_DES, 0.5)                       # gap
    assert len(s.samples) == 1
    moving = DP.TeachSession(n_samples=60)
    for k in range(60):
        T = T_DES.copy()
        T[0, 3] += 0.0001 * k                 # slow drift (6 mm over 1 s), small per-sample spread
        moving.add(T, k / 60)
    with pytest.raises(ValueError, match='stable'):
        moving.result(SIDE, 'DICT_4X4_50', 0, {})


@pytest.mark.parametrize('name,kw', [('ema', {'alpha': 0.3}), ('window', {'n': 5}),
                                     ('one_euro', {'min_cutoff_hz': 1.0, 'beta_t': 50.0, 'beta_r': 5.0})])
def test_filters_reduce_static_jitter_and_reset(name, kw):
    rng = np.random.default_rng(1)
    f = make_filter(name, **kw)
    raw, out = [], []
    for k in range(300):
        T = T_DES.copy()
        T[:3, 3] += rng.normal(0, 0.001, 3)
        raw.append(T[0, 3])
        out.append(f.update(T, k / 60)[0, 3])
    assert np.std(out[50:]) < 0.75 * np.std(raw[50:])
    f.reset()
    T = T_DES.copy()
    T[0, 3] += 1.0
    assert np.allclose(f.update(T, 10.0), T)   # after reset: no blending with the old pose


def test_none_filter_is_identity():
    f = make_filter('none')
    assert np.allclose(f.update(T_DES, 0.0), T_DES)
    with pytest.raises(ValueError):
        make_filter('kalman')


def test_teach_accepts_noisy_but_still_orientation():
    rng = np.random.default_rng(5)
    s = DP.TeachSession(n_samples=60)
    for k in range(60):                       # 1 deg orientation noise per sample, no motion
        s.add(make_transform(T_DES[:3, :3] @ rotvec_to_matrix(rng.normal(0, np.radians(0.6), 3)), T_DES[:3, 3]), k / 60)
    dp = s.result(SIDE, 'DICT_4X4_50', 0, {})
    assert dp.teach['rotation_rms_deg'] > 0.8 and dp.teach['rotation_drift_deg'] < 0.5


def test_marker_offset_has_no_lever_arm():
    T = T_DES.copy()
    T[:3, :3] = T[:3, :3] @ rotvec_to_matrix([0, np.radians(1.0), 0])   # 1 deg marker rotation, same position
    _, cam_offset, _ = DP.pose_difference(T, T_DES)
    assert DP.marker_offset(T, T_DES) < 1e-12
    assert cam_offset == pytest.approx(np.linalg.norm(T_DES[:3, 3]) * np.radians(1.0), rel=0.02)
