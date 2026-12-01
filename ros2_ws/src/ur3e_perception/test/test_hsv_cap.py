"""Method A (HSV cap segmentation, variants A0/A1/A2) on synthetic scenes with known geometry. Thresholds here are
TEST values for the synthetic colours only; real profiles are tuned on the D435 image with hsv_tuner."""
import cv2
import numpy as np
import pytest

from ur3e_perception.core.hsv_cap import (HsvCapParams, detect_caps, find_candidates, hsv_mask, load_params,
                                          save_params, score_candidate, suggest_range)


def bgr(h, s, v):
    return tuple(int(x) for x in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


def scene():
    img = np.full((480, 640, 3), bgr(30, 20, 200), np.uint8)                       # pale background
    cv2.rectangle(img, (250, 180), (390, 470), bgr(100, 60, 220), -1)                # transparent light-blue body
    cv2.ellipse(img, (320, 150), (45, 38), 0, 0, 360, bgr(112, 200, 90), -1)         # dark-blue cap
    cv2.rectangle(img, (20, 40), (200, 55), bgr(110, 210, 100), -1)                  # thin blue bar (aspect ~12)
    cv2.rectangle(img, (480, 300), (600, 330), bgr(112, 200, 95), -1)                # blue L shape
    cv2.rectangle(img, (480, 300), (510, 440), bgr(112, 200, 95), -1)
    return img


TUNED = HsvCapParams(h_min=100, h_max=125, s_min=120, s_max=255, v_min=40, v_max=170,
                     open_ksize=3, close_ksize=5, min_area_px=300, min_solidity=0.85, min_extent=0.55,
                     max_aspect=3.0, min_score=0.6)


def variant(rec, **kw):
    return HsvCapParams(**{**TUNED.__dict__, 'recovery': rec, **kw})


@pytest.mark.parametrize('rec', ['none', 'hull', 'highlight'])
def test_cap_is_the_only_detection_and_centroid_is_region_centre(rec):
    r = detect_caps(scene(), variant(rec), stamp=1.0, frame_id='camera_color_optical_frame')
    expected = {'none': ['aspect', 'solidity'], 'hull': ['aspect'], 'highlight': ['aspect', 'recovery']}[rec]
    accepted = [k for k in r.candidates if k.accepted]
    if rec == 'hull':                                   # A1 makes the L solid: it is accepted too (known weakness)
        assert len(accepted) == 2
        return
    assert len(r.frame.detections) == 1
    d = r.frame.detections[0]
    assert (d.method, d.label) == ('classical', 'cap') and r.frame.method == f'classical_hsv_{dict(none="A0", highlight="A2")[rec]}'
    assert np.allclose(d.center, (320, 150), atol=1.0)                               # centroid of the region
    assert d.mask.shape == r.colour_mask.shape and d.mask.dtype == bool
    assert 0.6 <= d.score <= 1.0 and r.frame.processing_time_s > 0
    assert sorted(k.reject_reason for k in r.candidates if not k.accepted) == expected


def cap_with_reflection():
    """Cap disc with a white specular streak crossing its rim (as in the 01/12 snapshots)."""
    img = np.full((300, 300, 3), bgr(30, 15, 60), np.uint8)                          # dark background
    cv2.circle(img, (150, 150), 70, bgr(112, 200, 90), -1)
    cv2.ellipse(img, (195, 115), (60, 22), -30, 0, 360, bgr(100, 25, 235), -1)       # bright, washed-out streak
    return img


def test_reflection_breaks_a0_and_is_recovered_by_a2():
    img = cap_with_reflection()
    a0 = detect_caps(img, variant('none', min_solidity=0.85))
    a2 = detect_caps(img, variant('highlight', min_solidity=0.85))
    k0 = max(a0.candidates, key=lambda k: k.area_px)
    k2 = max(a2.candidates, key=lambda k: k.area_px)
    assert not k0.accepted and k0.reject_reason == 'solidity'                          # notch at the rim
    assert k2.accepted and k2.solidity > 0.97 and 0.05 < k2.recovered_frac < 0.30
    assert np.allclose(k2.centroid, (150, 150), atol=3.0)                             # centroid back on the cap
    disc = np.zeros(img.shape[:2], np.uint8); cv2.circle(disc, (150, 150), 70, 255, -1)
    assert (k2.region & (disc == 0)).sum() < 0.02 * (disc > 0).sum()                  # nothing added outside the cap
    assert (a2.recovered_mask > 0).sum() > 0 and (a2.colour_mask > 0).sum() == (a0.colour_mask > 0).sum()


def test_a2_guard_rejects_filled_concavities():
    r = detect_caps(scene(), variant('highlight'))
    L = [k for k in r.candidates if k.bbox[0] >= 470][0]
    assert L.recovered_frac > 0.30 and L.reject_reason == 'recovery'


def test_transparent_body_is_excluded_by_the_profile():
    mask, _ = hsv_mask(scene(), TUNED)
    assert mask[400, 320] == 0 and mask[150, 320] == 255
    assert hsv_mask(scene(), variant('none', s_min=30))[0][400, 320] == 0              # still out: V too high
    assert hsv_mask(scene(), variant('none', s_min=30, v_max=255))[0][400, 320] == 255


def test_hue_wraps_around_180_and_multiple_intervals():
    img = np.zeros((40, 120, 3), np.uint8)
    img[:, :40] = bgr(175, 200, 200)
    img[:, 40:80] = bgr(3, 200, 200)
    img[:, 80:] = bgr(60, 200, 200)                                                    # green, second interval
    p = HsvCapParams(h_min=170, h_max=8, s_min=100, v_min=100, open_ksize=0, close_ksize=0)
    m = hsv_mask(img, p)[0]
    assert m[:, :80].all() and not m[:, 80:].any()
    p2 = HsvCapParams(**{**p.__dict__, 'extra_intervals': [[50, 70, 100, 255, 100, 255]]})
    assert hsv_mask(img, p2)[0].all()


def test_morphology_removes_speckle_and_fills_holes():
    img = np.full((200, 200, 3), bgr(30, 20, 200), np.uint8)
    cv2.circle(img, (100, 100), 40, bgr(112, 200, 90), -1)
    cv2.circle(img, (100, 100), 2, bgr(30, 20, 200), -1)                              # small hole
    img[10, 10] = bgr(112, 200, 90)                                                   # isolated speck
    m_raw = hsv_mask(img, variant('none', open_ksize=0, close_ksize=0))[0]
    m = hsv_mask(img, TUNED)[0]
    assert m_raw[10, 10] == 255 and m[10, 10] == 0
    assert m_raw[100, 100] == 0 and m[100, 100] == 255


def test_score_and_filters():
    assert score_candidate(1.0, 1.0, 1.0, 3.0) == pytest.approx(1.0)
    assert score_candidate(1.0, np.pi / 4, 1.0, 3.0) == pytest.approx(0.5 + 0.3 * np.pi / 4 + 0.2)   # disc
    assert score_candidate(1.0, 1.0, 3.0, 3.0) == pytest.approx(0.8)
    mask = np.zeros((100, 100), np.uint8)
    cv2.circle(mask, (50, 50), 5, 255, -1)                                            # area ~ 80 px
    cands = find_candidates(mask, HsvCapParams(min_area_px=200, recovery='none'))
    assert len(cands) == 1 and cands[0].reject_reason == 'area<min'


def test_params_yaml_roundtrip_overrides_and_validation(tmp_path):
    p = variant('highlight', profile='test_blue', extra_intervals=[[90, 95, 50, 255, 0, 255]])
    f = save_params(p, tmp_path / 'cap_hsv.yaml', meta={'note': 'test'})
    assert load_params(f) == p
    assert load_params(f, recovery='none').recovery == 'none'
    f.write_text('hsv_cap: {h_min: 10, hue_max: 20}\n')
    with pytest.raises(ValueError):
        load_params(f)
    for bad in (dict(s_min=200, s_max=100), dict(recovery='magic'), dict(extra_intervals=[[1, 2, 3]])):
        with pytest.raises(ValueError):
            HsvCapParams(**bad).validate()


def test_suggest_range_from_samples():
    rng = np.random.default_rng(0)
    s = np.c_[rng.normal(112, 2, 200), rng.normal(200, 10, 200), rng.normal(90, 10, 200)].clip(0, 255)
    r = suggest_range(s)
    assert r['h_min'] < 112 < r['h_max'] and r['h_max'] - r['h_min'] < 40
    assert r['s_min'] < 200 < r['s_max'] and r['v_min'] < 90 < r['v_max']
    wrap = np.c_[np.r_[rng.normal(177, 1, 100), rng.normal(2, 1, 100)] % 180, np.full(200, 200), np.full(200, 200)]
    w = suggest_range(wrap)
    assert w['h_min'] > w['h_max']                                                   # wrapping range
