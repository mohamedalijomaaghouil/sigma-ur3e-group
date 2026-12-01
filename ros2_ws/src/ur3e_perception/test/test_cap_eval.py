"""Evaluation protocol: dataset/folder loading, optional ground truth, per-image rows and summary."""
import json

import cv2
import numpy as np
import yaml

from ur3e_perception.core.cap_eval import evaluate, load_images, overlay_sheet, summarise, write_results
from ur3e_perception.core.hsv_cap import HsvCapParams, save_params


def bgr(h, s, v):
    return tuple(int(x) for x in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


def make_folder(tmp_path):
    d = tmp_path / 'set'
    d.mkdir()
    img = np.full((200, 200, 3), bgr(30, 15, 60), np.uint8)
    cv2.circle(img, (100, 90), 40, bgr(112, 200, 90), -1)
    cv2.imwrite(str(d / 'cap_raw.png'), img)
    gt = np.zeros((200, 200), np.uint8); cv2.circle(gt, (100, 90), 40, 255, -1)
    cv2.imwrite(str(d / 'cap_gt.png'), gt)
    cv2.imwrite(str(d / 'empty_raw.png'), np.full((200, 200, 3), bgr(30, 15, 60), np.uint8))
    (d / 'labels.yaml').write_text(yaml.safe_dump({'cap_raw.png': {'cap': True, 'center': [100, 90], 'mask': 'cap_gt.png'},
                                                   'empty_raw.png': {'cap': False}}))
    params = save_params(HsvCapParams(h_min=100, h_max=125, s_min=120, v_min=40, v_max=170), tmp_path / 'p.yaml')
    return d, params


def test_evaluate_with_ground_truth(tmp_path):
    d, params = make_folder(tmp_path)
    items = load_images(d)
    assert [i.name for i in items] == ['cap_raw.png', 'empty_raw.png']      # GT mask files are not inputs
    rows = {m: evaluate(items, m, str(params)) for m in ('A0', 'A2')}
    for m, rs in rows.items():
        cap = next(r for r in rs if r['image'] == 'cap_raw.png')
        assert cap['n_accepted'] == 1 and cap['center_err_px'] < 1.0 and cap['iou'] > 0.95
        s = summarise(rs)
        assert s['detected_on_positive'] == 1 and s['false_positive_images'] == 0 and s['n_negative'] == 1
    path = write_results(tmp_path / 'out', rows, params, d)
    summary = json.loads(path.read_text())
    assert set(summary['methods']) == {'A0', 'A2'} and (tmp_path / 'out' / 'A2_per_image.csv').is_file()
    sheet = overlay_sheet(items, ['A0', 'A2'], str(params))
    assert sheet.shape[0] == 2 * 100 and sheet.shape[1] == 2 * 100
