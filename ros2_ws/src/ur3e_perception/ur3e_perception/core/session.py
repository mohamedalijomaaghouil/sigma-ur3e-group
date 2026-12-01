"""Guided recording sessions for detector validation (pure, unit-tested, no ROS).

A session YAML lists test conditions recorded one after the other with FIXED detector parameters:

    session: B01                       # e.g. bottle 01
    params_file: <yaml>                # detector parameters, locked for the whole session (relative to this file)
    record_root: <dir>                 # where datasets go (relative to the repo root)
    record_hz: 5
    conditions:
      - {id: c01, name: top_view, cap_present: true, duration_s: 10, instruction: '...'}
      - {id: c09, name: absent, cap_present: false, duration_s: 10, record_hz: 5, instruction: '...'}

Each condition becomes D2 datasets `<record_root>/<session>_<id>_<name>[_takeN]_{raw,annotated}` plus
`labels.yaml` (cap present/absent per frame, for `cap_eval`), `detector_params.yaml` (exact copy) and a line in
`<record_root>/session_log.csv`. The raw images are method-independent: any later detector can be evaluated on them.
"""
from __future__ import annotations

import csv
import hashlib
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import yaml


@dataclass
class Condition:
    id: str
    name: str
    cap_present: bool
    duration_s: float
    instruction: str
    record_hz: Optional[float] = None


@dataclass
class Session:
    name: str
    params_file: Path
    record_root: Path
    record_hz: float
    conditions: List[Condition]
    source: Path


def load_session(path, repo_root) -> Session:
    path = Path(path)
    doc = yaml.safe_load(path.read_text()) or {}
    for key in ('session', 'params_file', 'record_root', 'conditions'):
        if key not in doc:
            raise ValueError(f'session file misses "{key}"')
    conds = []
    seen = set()
    for c in doc['conditions']:
        cond = Condition(id=str(c['id']), name=str(c['name']), cap_present=bool(c['cap_present']),
                         duration_s=float(c.get('duration_s', 10.0)), instruction=str(c.get('instruction', '')),
                         record_hz=float(c['record_hz']) if c.get('record_hz') else None)
        if cond.id in seen:
            raise ValueError(f'duplicate condition id {cond.id}')
        if cond.duration_s <= 0:
            raise ValueError(f'{cond.id}: duration_s must be > 0')
        seen.add(cond.id)
        conds.append(cond)
    if not conds:
        raise ValueError('session has no conditions')
    params = Path(doc['params_file'])
    params = params if params.is_absolute() else (path.parent / params).resolve()
    if not params.is_file():
        raise ValueError(f'params_file not found: {params}')
    root = Path(doc['record_root'])
    root = root if root.is_absolute() else (Path(repo_root) / root)
    return Session(name=str(doc['session']), params_file=params, record_root=root,
                   record_hz=float(doc.get('record_hz', 5.0)), conditions=conds, source=path)


def sha256(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dataset_base(session: Session, cond: Condition) -> str:
    """Unique base name for this condition's datasets (adds _take2, _take3 ... if already recorded)."""
    base = f'{session.name}_{cond.id}_{cond.name}'
    name, k = base, 1
    while (session.record_root / f'{name}_raw').exists() or (session.record_root / f'{name}_annotated').exists():
        k += 1
        name = f'{base}_take{k}'
    return name


def write_labels(dataset_dir, cap_present: bool) -> Path:
    """labels.yaml for every frame of a D2 dataset (image file name -> {cap: bool})."""
    dataset_dir = Path(dataset_dir)
    with (dataset_dir / 'frames.csv').open() as f:
        names = [Path(r['file']).name for r in csv.DictReader(f)]
    out = dataset_dir / 'labels.yaml'
    out.write_text(yaml.safe_dump({n: {'cap': bool(cap_present)} for n in names}, sort_keys=True))
    return out


def log_take(session: Session, cond: Condition, base: str, frames: int, started: str, stopped: str,
             params_sha: str) -> Path:
    log = session.record_root / 'session_log.csv'
    new = not log.exists()
    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open('a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['session', 'condition', 'name', 'cap_present', 'dataset', 'frames', 'started', 'stopped',
                        'params_file', 'params_sha256'])
        w.writerow([session.name, cond.id, cond.name, int(cond.cap_present), base, frames, started, stopped,
                    str(session.params_file), params_sha])
    return log


def recorded_conditions(session: Session) -> set:
    """Condition ids already recorded (from session_log.csv)."""
    log = session.record_root / 'session_log.csv'
    if not log.is_file():
        return set()
    with log.open() as f:
        return {r['condition'] for r in csv.DictReader(f) if int(r.get('frames') or 0) > 0}
