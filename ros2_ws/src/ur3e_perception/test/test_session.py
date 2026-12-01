"""Guided validation sessions: condition file, unique dataset names, labels and session log."""
import csv

import pytest
import yaml

from ur3e_perception.core.session import dataset_base, load_session, log_take, recorded_conditions, sha256, write_labels


def make(tmp_path, conds=None):
    (tmp_path / 'p.yaml').write_text('hsv_cap: {h_min: 100}\n')
    doc = {'session': 'B01', 'params_file': 'p.yaml', 'record_root': 'rec', 'record_hz': 5,
           'conditions': conds or [{'id': 'c01', 'name': 'top', 'cap_present': True, 'duration_s': 3, 'instruction': 'x'},
                                   {'id': 'c09', 'name': 'absent', 'cap_present': False, 'record_hz': 10}]}
    f = tmp_path / 's.yaml'
    f.write_text(yaml.safe_dump(doc))
    return f


def test_load_and_names(tmp_path):
    s = load_session(make(tmp_path), repo_root=tmp_path)
    assert s.name == 'B01' and s.params_file == (tmp_path / 'p.yaml').resolve() and s.record_root == tmp_path / 'rec'
    assert [c.id for c in s.conditions] == ['c01', 'c09'] and s.conditions[1].record_hz == 10 and s.conditions[1].duration_s == 10
    c = s.conditions[0]
    assert dataset_base(s, c) == 'B01_c01_top'
    (s.record_root / 'B01_c01_top_raw').mkdir(parents=True)
    assert dataset_base(s, c) == 'B01_c01_top_take2'
    with pytest.raises(ValueError):
        load_session(make(tmp_path, [{'id': 'a', 'name': 'x', 'cap_present': True}] * 2), repo_root=tmp_path)


def test_labels_and_log(tmp_path):
    s = load_session(make(tmp_path), repo_root=tmp_path)
    d = tmp_path / 'ds'
    d.mkdir()
    (d / 'frames.csv').write_text('index,file\n0,images/000000.png\n1,images/000001.png\n')
    labels = yaml.safe_load(write_labels(d, False).read_text())
    assert labels == {'000000.png': {'cap': False}, '000001.png': {'cap': False}}
    log = log_take(s, s.conditions[1], 'B01_c09_absent', 2, 't0', 't1', sha256(s.params_file))
    log_take(s, s.conditions[0], 'B01_c01_top', 15, 't2', 't3', sha256(s.params_file))
    rows = list(csv.DictReader(log.open()))
    assert [r['condition'] for r in rows] == ['c09', 'c01'] and rows[0]['cap_present'] == '0' and len(rows[0]['params_sha256']) == 64
    assert recorded_conditions(s) == {'c09', 'c01'}
