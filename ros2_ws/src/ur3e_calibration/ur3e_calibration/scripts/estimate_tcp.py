"""Offline TCP estimation by pivot calibration, compared with the default (OnRobot) TCP.

    ros2 run ur3e_calibration estimate_tcp \
        --config  experiments/tcp/<run>/config.yaml \
        --poses   experiments/tcp/<run>/poses_A.yaml \
        --validation experiments/tcp/<run>/poses_B.yaml \
        --output-dir experiments/tcp/<run>

(or `python3 -m ur3e_calibration.scripts.estimate_tcp ...` from ros2_ws/src/ur3e_calibration)

Reads only files. Never talks to the robot and never changes its TCP.
Writes tcp_result.yaml (candidate calibration file), metrics.json (dashboard) and residuals.csv.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np

from ur3e_calibration.core.pivot import (compare_with_tcp, leave_one_out_errors, pivot_calibration, rms,
                                         tool_point_spread)
from ur3e_calibration.core.rotations import matrix_to_quat, matrix_to_rotvec
from ur3e_calibration.core.tcp_io import load_config, load_pose_set, pointer_offset, reference_tcp, save_yaml

MM = 1000.0
PRIMARY = 'Pivot calibration (least squares)'


def _git(*args) -> str:
    try:
        return subprocess.run(['git', *args], capture_output=True, text=True, check=True,
                              cwd=Path(__file__).parent).stdout.strip()
    except Exception:
        return ''


def _git_commit() -> str:
    """HEAD, with '-dirty' if this package has uncommitted changes (results not reproducible from HEAD)."""
    commit = _git('rev-parse', 'HEAD')
    if commit and _git('status', '--porcelain', '--', str(Path(__file__).parents[2])):
        commit += '-dirty'
    return commit


def _rel(path) -> str:
    """Path relative to the repository root when inside it (portable records)."""
    root = _git('rev-parse', '--show-toplevel')
    p = Path(path).resolve()
    try:
        return str(p.relative_to(root)) if root else str(path)
    except ValueError:
        return str(path)


def _l(v):
    return None if v is None else [float(x) for x in np.asarray(v).ravel()]


def _mm(v, nd=4):
    return None if v is None or not np.isfinite(v) else round(float(v) * MM, nd)


def controller_tcp(R, t, controller):
    """Per-pose T_tool0_tcpctrl = inv(T_base_tool0) T_base_tool0_controller, both in the same base frame.
    Returns (mean position, max position deviation, R of the first pose)."""
    Rc, tc = controller
    pos = np.einsum('nji,nj->ni', R, tc - t)                   # R_i^T (tc_i - t_i)
    Rrel = np.einsum('nji,njk->nik', R, Rc)                    # R_i^T Rc_i
    mean = pos.mean(axis=0)
    return mean, float(np.linalg.norm(pos - mean, axis=1).max()), Rrel[0], Rrel


def estimate(config_path, poses_path, validation_paths, output_dir, experiment_id='', title=''):
    config = load_config(config_path)
    solver = config.get('solver') or {}
    kw = {k: solver[k] for k in ('min_poses', 'max_condition', 'min_spread_deg') if k in solver}
    ref = reference_tcp(config)
    p_tcp_point = pointer_offset(config)
    ref_name = (config.get('default_tcp') or {}).get('name') or 'Default TCP (OnRobot)'

    meta, R, t, controller = load_pose_set(poses_path)
    sets = [(Path(p), *load_pose_set(p)) for p in validation_paths]
    for p, m, *_ in sets:
        if (m['base_frame'], m['flange_frame']) != (meta['base_frame'], meta['flange_frame']):
            raise ValueError(f'{p}: frames differ from the fit set')
    sources = {meta['source'], *(m['source'] for _, m, *_ in sets)}
    if len(sources) > 1:
        raise ValueError('do not mix synthetic and robot pose sets')
    synthetic = sources == {'synthetic'}

    fit = pivot_calibration(R, t, **kw)
    loo = leave_one_out_errors(R, t, **kw)
    limitations = list(fit.warnings)
    limitations.append('Position only: the TCP orientation is kept from the default TCP, not estimated.')
    if synthetic:
        limitations.append('Synthetic poses: validates the software only, says nothing about our gripper.')

    cmp = None
    default_point = None
    if ref is None:
        limitations.append('Default TCP not filled in config.yaml: no comparison.')
    else:
        cmp = compare_with_tcp(fit.p_tool0_tip, ref[0], ref[1], p_tcp_point)
        default_point = cmp['predicted_tool0']

    # Independent validation: other pose sets (other session and/or other divot).
    val_rows, val_sets = [], []
    pooled_pivot, pooled_default, repeat = [], [], []
    for path, m, Rv, tv, _ in sets:
        s_piv = tool_point_spread(Rv, tv, fit.p_tool0_tip)
        pooled_pivot.extend(s_piv['distances'])
        entry = {'file': _rel(path), 'session': m.get('session'), 'pivot_id': m.get('pivot_id'),
                 'n_poses': len(Rv), 'pivot_estimate_spread_rms_m': s_piv['rms'], 'pivot_estimate_spread_max_m': s_piv['max']}
        if default_point is not None:
            s_def = tool_point_spread(Rv, tv, default_point)
            pooled_default.extend(s_def['distances'])
            entry['default_tcp_spread_rms_m'] = s_def['rms']
        try:
            refit = pivot_calibration(Rv, tv, **kw)
            d = float(np.linalg.norm(refit.p_tool0_tip - fit.p_tool0_tip))
            repeat.append(d)
            entry['refit_tool0_tip_m'] = _l(refit.p_tool0_tip)
            entry['repeatability_m'] = d
        except ValueError as e:
            entry['refit_error'] = str(e)
        val_sets.append(entry)
        for i, dist in enumerate(s_piv['distances']):
            val_rows.append((path.stem, i, None, None, None, dist, None))
    if not sets:
        limitations.append('No independent validation set: only leave-one-out on the fit poses.')

    ctrl = None
    if controller is not None:
        mean, dev, Rrel0, Rrel = controller_tcp(R, t, controller)
        ctrl = {'position_m': _l(mean), 'max_position_deviation_m': dev,
                'rotation_vector_rad': _l(matrix_to_rotvec(Rrel0))}
        if ref is not None:
            ctrl['position_vs_default_m'] = float(np.linalg.norm(mean - ref[1]))
            ctrl['rotation_vs_default_deg'] = float(np.degrees(np.linalg.norm(matrix_to_rotvec(ref[0].T @ Rrel0))))

    # ---------------------------------------------------------------- outputs
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    if not (out / 'config.yaml').exists():
        shutil.copyfile(config_path, out / 'config.yaml')
    commit = _git_commit()
    today = dt.date.today().isoformat()
    experiment_id = experiment_id or out.name

    tcp_position = cmp['tcp_position_from_pivot'] if cmp else fit.p_tool0_tip
    result = {
        'schema_version': 1,
        'kind': 'tcp_calibration',
        'status': 'candidate',  # promoted to ur3e_bringup/config/calibration/tcp.yaml only after review
        'source': 'synthetic' if synthetic else 'robot',
        'created': dt.datetime.now().isoformat(timespec='seconds'),
        'git_commit': commit,
        'parent_frame': meta['flange_frame'],
        'child_frame': 'gripper_tcp',
        'method': 'pivot calibration, linear least squares, position only',
        'position_m': _l(tcp_position),
        'position_std_m': _l(fit.std_tool0_tip),
        'orientation_source': 'default TCP (not estimated)' if ref else 'unknown',
        'rotation_vector_rad': _l(matrix_to_rotvec(ref[0])) if ref else None,
        'quaternion_xyzw': _l(matrix_to_quat(ref[0])) if ref else None,
        'pivoted_point': {'in_tool0_m': _l(fit.p_tool0_tip), 'in_default_tcp_m': _l(p_tcp_point),
                          'pointer_used': bool((config.get('pointer') or {}).get('used', False))},
        'pivot_point_in_base_m': _l(fit.p_base_pivot),
        'base_frame': meta['base_frame'],
        'default_tcp': None if ref is None else {
            'name': ref_name, 'position_m': _l(ref[1]), 'rotation_vector_rad': _l(matrix_to_rotvec(ref[0]))},
        'comparison': None if cmp is None else {
            'delta_tool0_m': _l(cmp['delta_tool0']), 'delta_tcp_m': _l(cmp['delta_tcp']), 'delta_norm_m': cmp['delta_norm']},
        'fit': {'n_poses': fit.n_poses, 'rmse_m': fit.rmse, 'max_residual_m': float(fit.residual_norms.max()),
                'loo_rmse_m': rms(loo), 'condition_number': fit.condition_number,
                'rotation_spread_deg': fit.rotation_spread_deg, 'warnings': fit.warnings},
        'validation': val_sets,
        'controller_tcp': ctrl,
        'inputs': {'config': _rel(config_path), 'poses': _rel(poses_path), 'validation': [_rel(p) for p in validation_paths]},
    }
    save_yaml(out / 'tcp_result.yaml', result)

    with open(out / 'residuals.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['set', 'pose_id', 'res_x_mm', 'res_y_mm', 'res_z_mm', 'norm_mm', 'loo_mm'])
        for i, (r, n, lo) in enumerate(zip(fit.residuals, fit.residual_norms, loo)):
            w.writerow([Path(poses_path).stem, i, *[round(x * MM, 4) for x in r], round(n * MM, 4), round(lo * MM, 4)])
        for s, i, *_, dist, _lo in val_rows:
            w.writerow([s, i, '', '', '', round(dist * MM, 4), ''])

    primary = {'n_poses': fit.n_poses, 'fit_spread_rms_mm': _mm(fit.rmse), 'fit_max_mm': _mm(fit.residual_norms.max()),
               'loo_rmse_mm': _mm(rms(loo)), 'validation_spread_rms_mm': _mm(rms(pooled_pivot)) if pooled_pivot else None,
               'repeatability_mm': _mm(max(repeat)) if repeat else None,
               'tip_std_mm': _mm(np.linalg.norm(fit.std_tool0_tip)),
               'condition_number': round(fit.condition_number, 2), 'rotation_spread_deg': round(fit.rotation_spread_deg, 1)}
    methods = [{'name': PRIMARY, 'role': 'primary', 'metrics': primary}]
    if ref is not None:
        s_fit = tool_point_spread(R, t, default_point)
        methods.append({'name': ref_name, 'role': 'reference', 'metrics': {
            'n_poses': fit.n_poses, 'fit_spread_rms_mm': _mm(s_fit['rms']), 'fit_max_mm': _mm(s_fit['max']),
            'validation_spread_rms_mm': _mm(rms(pooled_default)) if pooled_default else None,
            'delta_to_pivot_mm': _mm(cmp['delta_norm']),
            'delta_x_tcp_mm': _mm(cmp['delta_tcp'][0]), 'delta_y_tcp_mm': _mm(cmp['delta_tcp'][1]),
            'delta_z_tcp_mm': _mm(cmp['delta_tcp'][2])}})
    if ctrl is not None:
        methods.append({'name': 'Controller TCP (tool0_controller)', 'role': 'reference', 'metrics': {
            'position_vs_default_mm': _mm(ctrl.get('position_vs_default_m')),
            'rotation_vs_default_deg': None if 'rotation_vs_default_deg' not in ctrl else round(ctrl['rotation_vs_default_deg'], 3),
            'max_position_deviation_mm': _mm(ctrl['max_position_deviation_m'])}})

    metrics = {
        'schema_version': 1,
        'subsystem': 'tcp',
        'experiment_id': experiment_id,
        'title': title or ('Pivot calibration vs default TCP' + (' (synthetic)' if synthetic else '')),
        'date': today,
        'git_commit': commit,
        'validation_level': 'offline' if synthetic else 'hardware',
        'dataset': ', '.join(_rel(p) for p in [poses_path, *validation_paths]),
        'methods': methods,
        'selected_method': None,
        'conclusion': '',
        'limitations': limitations,
    }
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    return result, metrics


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True, help='experiment config.yaml (default TCP, pointer offset)')
    ap.add_argument('--poses', required=True, help='flange pose set used for the fit')
    ap.add_argument('--validation', action='append', default=[], help='independent pose set (repeatable)')
    ap.add_argument('--output-dir', required=True)
    ap.add_argument('--experiment-id', default='')
    ap.add_argument('--title', default='')
    a = ap.parse_args(argv)
    result, metrics = estimate(a.config, a.poses, a.validation, a.output_dir, a.experiment_id, a.title)
    print(f"tool point in {result['parent_frame']} (mm): {np.round(np.array(result['pivoted_point']['in_tool0_m']) * MM, 3)}")
    for m in metrics['methods']:
        print(f"{m['role']:>9}  {m['name']}: {m['metrics']}")
    for lim in metrics['limitations']:
        print(f'  note: {lim}')
    print(f"wrote {a.output_dir}/tcp_result.yaml, metrics.json, residuals.csv")


if __name__ == '__main__':
    main()
