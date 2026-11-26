"""Offline TCP estimation by pivot calibration, compared with named reference TCPs (e.g. the PolyScope
TCPs OnRobot_Default and gripper_OnRobot) on the same, independent pose sets.

    ros2 run ur3e_calibration estimate_tcp \
        --config  experiments/tcp/<run>/config.yaml \
        --poses   experiments/tcp/<run>/poses_A.yaml \
        --validation experiments/tcp/<run>/poses_B.yaml \
        --output-dir experiments/tcp/<run>

(or `python3 -m ur3e_calibration.scripts.estimate_tcp ...` from ros2_ws/src/ur3e_calibration)

Reads only files. Never talks to the robot and never changes its TCP.
Writes tcp_result.yaml (candidate calibration file), metrics.json (dashboard) and residuals.csv.
Robot data is never marked "validated" here: if every automatic check passes, the result is
`hardware_validation: pending_review`; the group decides after review (docs/TCP_CALIBRATION.md §4).

    ros2 run ur3e_calibration check_controller_fk --config <config.yaml> --poses <poses.yaml>

checks only that ROS forward kinematics (tool0) and the controller (tool0_controller) agree with the
active pendant TCP, before any pivot set is recorded (protocol step "FK consistency").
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
from ur3e_calibration.core.rotations import matrix_to_quat, matrix_to_rotvec, rotation_angle
from ur3e_calibration.core.tcp_io import (load_config, load_pose_set, pointer_offset, pointer_std, reference_tcps,
                                          save_yaml)

MM = 1000.0
PRIMARY = 'Pivot calibration (least squares)'
# Preliminary: controller TCP (tool0_controller) vs ROS FK (tool0) * active pendant TCP.
CONTROLLER_LIMITS = {'position_mm': 0.5, 'deviation_mm': 0.5, 'rotation_deg': 0.1}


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


def controller_consistency(R, t, controller, active=None, limits=CONTROLLER_LIMITS) -> dict:
    """Compare the controller pose with ROS FK, pose by pose.

    T_tool0_ctrl,i = inv(T_base_tool0,i) T_base_tool0_controller,i should equal the active pendant TCP
    for every pose. A constant offset means a wrong/other TCP (or a typo); an offset that changes with
    the arm configuration means the TF kinematics differ from the controller's (factory calibration not
    loaded). active: reference dict (R, t, name) of the TCP active on the pendant, or None.
    """
    Rc, tc, idx = controller
    Rf, tf = R[idx], t[idx]
    pos = np.einsum('nji,nj->ni', Rf, tc - tf)                 # R_i^T (tc_i - t_i)
    Rrel = np.einsum('nji,njk->nik', Rf, Rc)                   # R_i^T Rc_i
    mean = pos.mean(axis=0)
    dev = np.linalg.norm(pos - mean, axis=1)
    out = {'n_poses': int(len(idx)), 'position_m': _l(mean), 'rotation_vector_rad': _l(matrix_to_rotvec(Rrel[0])),
           'max_position_deviation_m': float(dev.max()), 'active_tcp': None, 'consistent': None}
    if active is not None:
        err = np.linalg.norm(pos - active['t'], axis=1)
        rot = np.degrees([rotation_angle(active['R'].T @ Ri) for Ri in Rrel])
        out.update({'active_tcp': active['name'], 'mean_position_error_m': float(np.linalg.norm(mean - active['t'])),
                    'max_position_error_m': float(err.max()), 'max_rotation_error_deg': float(np.max(rot))})
        out['consistent'] = bool(err.max() * MM <= limits['position_mm'] and dev.max() * MM <= limits['deviation_mm']
                                 and np.max(rot) <= limits['rotation_deg'])
        if np.linalg.norm(mean) * MM < limits['position_mm'] and np.linalg.norm(active['t']) * MM > limits['position_mm']:
            out['hint'] = 'tool0_controller ~ tool0: the controller reports no TCP offset (another TCP active?)'
    out['limits'] = dict(limits)
    return out


def _check_independent(fit_path, fit_meta, t_fit, sets) -> None:
    """Refuse validation data that is (part of) the fit data."""
    seen = {Path(fit_path).resolve()}
    for path, m, _Rv, tv, _ in sets:
        rp = Path(path).resolve()
        if rp in seen:
            raise ValueError(f'{path}: used twice (fit and validation sets must be different files)')
        seen.add(rp)
        if m.get('session') and (m.get('session'), m.get('pivot_id')) == (fit_meta.get('session'), fit_meta.get('pivot_id')):
            raise ValueError(f'{path}: same session and pivot_id as the fit set; a repeat needs its own pivot_id (e.g. A2)')
        if len(tv) and len(t_fit) and np.any(np.all(np.isclose(tv[:, None, :], t_fit[None, :, :], rtol=0, atol=1e-12), axis=2)):
            raise ValueError(f'{path}: contains poses identical to fit poses; validation data must be independent')


def _kinematics(metas) -> dict:
    """Kinematic model shared by all pose sets (robot data); refuses mixed models."""
    models = {((m.get('kinematics') or {}).get('model', 'unknown'), (m.get('kinematics') or {}).get('sha256', '')) for m in metas}
    if len(models) > 1:
        raise ValueError(f'pose sets were recorded with different kinematic models: {sorted(models)}')
    model, sha = models.pop()
    return {'model': model, 'sha256': sha}


def _active_reference(config, refs):
    name = config.get('active_tcp')
    if not name:
        return None
    for r in refs:
        if r['name'] == name:
            if r['R'] is None:
                raise ValueError(f'active_tcp {name} has no values')
            return r
    raise ValueError(f'active_tcp {name} is not one of the reference_tcps')


def estimate(config_path, poses_path, validation_paths, output_dir, experiment_id='', title=''):
    config = load_config(config_path)
    solver = config.get('solver') or {}
    kw = {k: solver[k] for k in ('min_poses', 'max_condition', 'min_spread_deg') if k in solver}
    refs = reference_tcps(config)
    pointer = config.get('pointer') or {}
    point_name = pointer.get('reference_point', 'pivoted point')
    p_shared = pointer_offset(config)
    p_std = pointer_std(config)

    meta, R, t, controller = load_pose_set(poses_path)
    sets = [(Path(p), *load_pose_set(p)) for p in validation_paths]
    for p, m, *_ in sets:
        if (m['base_frame'], m['flange_frame']) != (meta['base_frame'], meta['flange_frame']):
            raise ValueError(f'{p}: frames differ from the fit set')
    sources = {meta['source'], *(m['source'] for _, m, *_ in sets)}
    if len(sources) > 1:
        raise ValueError('do not mix synthetic and robot pose sets')
    synthetic = sources == {'synthetic'}
    _check_independent(poses_path, meta, t, sets)
    kinematics = None if synthetic else _kinematics([meta, *(m for _, m, *_ in sets)])

    fit = pivot_calibration(R, t, **kw)
    loo = leave_one_out_errors(R, t, **kw)
    loo_skipped = int(np.sum(~np.isfinite(loo)))
    limitations = list(fit.warnings)
    limitations.append('Position only: the TCP orientation is kept from the reference TCP, not estimated.')
    if synthetic:
        limitations.append('Synthetic poses: validates the software only, says nothing about our gripper.')
    elif kinematics['model'] != 'calibrated':
        limitations.append('TF used nominal kinematics (factory calibration not loaded): hardware checks cannot pass.')
    if loo_skipped:
        limitations.append(f'Leave-one-out: {loo_skipped} pose(s) skipped (remaining poses too few or rank deficient).')
    if p_std is None:
        limitations.append('Pointer-offset uncertainty (pointer.tip_in_tcp_std_m) not given: differences cannot be judged.')

    # ---------------------------------------------------------------- reference TCPs, same physical point
    compared = []
    for ref in refs:
        if ref['R'] is None:
            limitations.append(f"Reference TCP {ref['name']} has no values: not compared.")
            continue
        own = ref['pointer_tip_in_tcp_m']
        if own is None and (not ref.get('represents') or not point_name or ref.get('represents') != point_name):
            limitations.append(f"Reference TCP {ref['name']} not compared: it represents {ref.get('represents')!r}, "
                               f"the pointer offset is given from {point_name!r} (give pointer_tip_in_tcp_m for it).")
            continue
        p_ptr = own if own is not None else p_shared
        cmp = compare_with_tcp(fit.p_tool0_tip, ref['R'], ref['t'], p_ptr)
        sigma = None if p_std is None else float(np.hypot(np.linalg.norm(fit.std_tool0_tip), np.linalg.norm(p_std)))
        compared.append({'ref': ref, 'p_ptr': p_ptr, 'cmp': cmp, 'sigma': sigma,
                         'fit_spread': tool_point_spread(R, t, cmp['predicted_tool0'])})
    if not refs:
        limitations.append('No reference TCP in config.yaml: no comparison.')

    # ---------------------------------------------------------------- independent validation
    val_rows, val_sets, pooled_pivot, repeat = [], [], [], []
    pooled_ref = {c['ref']['name']: [] for c in compared}
    for path, m, Rv, tv, _ in sets:
        s_piv = tool_point_spread(Rv, tv, fit.p_tool0_tip)
        pooled_pivot.extend(s_piv['distances'])
        entry = {'file': _rel(path), 'session': m.get('session'), 'pivot_id': m.get('pivot_id'),
                 'n_poses': len(Rv), 'pivot_estimate_spread_rms_m': s_piv['rms'], 'pivot_estimate_spread_max_m': s_piv['max'],
                 'reference_spread_rms_m': {}}
        for c in compared:
            s_ref = tool_point_spread(Rv, tv, c['cmp']['predicted_tool0'])
            pooled_ref[c['ref']['name']].extend(s_ref['distances'])
            entry['reference_spread_rms_m'][c['ref']['name']] = s_ref['rms']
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
            val_rows.append((path.stem, i, dist))
    if not sets:
        limitations.append('No independent validation set: only leave-one-out on the fit poses.')

    # ---------------------------------------------------------------- controller vs ROS FK
    ctrl = None
    if controller is not None:
        ctrl = controller_consistency(R, t, controller, _active_reference(config, refs))
        if len(controller[2]) < len(R):
            limitations.append(f'Controller pose missing for {len(R) - len(controller[2])} fit pose(s).')
        if ctrl['consistent'] is None:
            limitations.append('active_tcp not declared in config.yaml: controller TCP not checked against it.')
    elif not synthetic:
        limitations.append('No controller pose recorded: ROS FK not checked against the controller.')

    # ---------------------------------------------------------------- automatic checks (robot data only)
    checks = None
    if not synthetic:
        checks = {'kinematics_calibrated': kinematics['model'] == 'calibrated',
                  'controller_consistent': bool(ctrl and ctrl['consistent']),
                  'independent_validation_set': bool(sets),
                  'no_solver_warnings': not fit.warnings,
                  'leave_one_out_complete': loo_skipped == 0,
                  'pointer_uncertainty_given': p_std is not None,
                  'reference_compared': bool(compared)}
    hardware_validation = 'not_applicable' if synthetic else ('pending_review' if all(checks.values()) else 'checks_failed')

    # ---------------------------------------------------------------- outputs
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    if not (out / 'config.yaml').exists():
        shutil.copyfile(config_path, out / 'config.yaml')
    commit = _git_commit()
    today = dt.date.today().isoformat()
    experiment_id = experiment_id or out.name

    main = compared[0] if compared else None   # orientation (and TCP frame) of the candidate
    tcp_position = main['cmp']['tcp_position_from_pivot'] if main else fit.p_tool0_tip
    result = {
        'schema_version': 2,
        'kind': 'tcp_calibration',
        'status': 'candidate',  # promoted to ur3e_bringup/config/calibration/tcp.yaml only after review
        'source': 'synthetic' if synthetic else 'robot',
        'hardware_validation': hardware_validation,
        'checks': checks,
        'kinematics': kinematics,
        'created': dt.datetime.now().isoformat(timespec='seconds'),
        'git_commit': commit,
        'parent_frame': meta['flange_frame'],
        'child_frame': 'gripper_tcp',
        'method': 'pivot calibration, linear least squares, position only',
        'position_m': _l(tcp_position),
        'position_std_m': _l(fit.std_tool0_tip),
        'orientation_source': f"reference TCP {main['ref']['name']} (not estimated)" if main else 'unknown',
        'rotation_vector_rad': _l(matrix_to_rotvec(main['ref']['R'])) if main else None,
        'quaternion_xyzw': _l(matrix_to_quat(main['ref']['R'])) if main else None,
        'pivoted_point': {'in_tool0_m': _l(fit.p_tool0_tip), 'reference_point': point_name,
                          'pointer_used': bool(pointer.get('used', False)), 'pointer_tip_in_tcp_m': _l(p_shared),
                          'pointer_tip_in_tcp_std_m': _l(p_std)},
        'pivot_point_in_base_m': _l(fit.p_base_pivot),
        'base_frame': meta['base_frame'],
        'comparisons': [{
            'name': c['ref']['name'], 'source': c['ref'].get('source', ''), 'represents': c['ref'].get('represents'),
            'validation_status': c['ref'].get('validation_status', 'unknown'),
            'position_m': _l(c['ref']['t']), 'rotation_vector_rad': _l(matrix_to_rotvec(c['ref']['R'])),
            'pointer_tip_in_tcp_m': _l(c['p_ptr']), 'predicted_tool0_m': _l(c['cmp']['predicted_tool0']),
            'delta_tool0_m': _l(c['cmp']['delta_tool0']), 'delta_tcp_m': _l(c['cmp']['delta_tcp']),
            'delta_norm_m': c['cmp']['delta_norm'], 'combined_sigma_m': c['sigma'],
            'fit_spread_rms_m': c['fit_spread']['rms'],
            'validation_spread_rms_m': rms(pooled_ref[c['ref']['name']]) if pooled_ref[c['ref']['name']] else None,
        } for c in compared],
        'fit': {'n_poses': fit.n_poses, 'rmse_m': fit.rmse, 'max_residual_m': float(fit.residual_norms.max()),
                'loo_rmse_m': rms(loo), 'loo_skipped': loo_skipped, 'condition_number': fit.condition_number,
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
            w.writerow([Path(poses_path).stem, i, *[round(x * MM, 4) for x in r], round(n * MM, 4),
                        round(lo * MM, 4) if np.isfinite(lo) else ''])
        for s, i, dist in val_rows:
            w.writerow([s, i, '', '', '', round(dist * MM, 4), ''])

    primary = {'n_poses': fit.n_poses, 'fit_spread_rms_mm': _mm(fit.rmse), 'fit_max_mm': _mm(fit.residual_norms.max()),
               'loo_rmse_mm': _mm(rms(loo)), 'validation_spread_rms_mm': _mm(rms(pooled_pivot)) if pooled_pivot else None,
               'repeatability_mm': _mm(max(repeat)) if repeat else None,
               'tip_std_mm': _mm(np.linalg.norm(fit.std_tool0_tip)),
               'condition_number': round(fit.condition_number, 2), 'rotation_spread_deg': round(fit.rotation_spread_deg, 1)}
    methods = [{'name': PRIMARY, 'role': 'primary', 'metrics': primary}]
    for c in compared:
        name = c['ref']['name']
        methods.append({'name': name, 'role': 'reference', 'metrics': {
            'n_poses': fit.n_poses, 'fit_spread_rms_mm': _mm(c['fit_spread']['rms']), 'fit_max_mm': _mm(c['fit_spread']['max']),
            'validation_spread_rms_mm': _mm(rms(pooled_ref[name])) if pooled_ref[name] else None,
            'delta_to_pivot_mm': _mm(c['cmp']['delta_norm']),
            'delta_x_tcp_mm': _mm(c['cmp']['delta_tcp'][0]), 'delta_y_tcp_mm': _mm(c['cmp']['delta_tcp'][1]),
            'delta_z_tcp_mm': _mm(c['cmp']['delta_tcp'][2]),
            'delta_over_sigma': None if c['sigma'] is None else round(c['cmp']['delta_norm'] / c['sigma'], 2)}})
    if ctrl is not None:
        methods.append({'name': 'Controller TCP (tool0_controller)', 'role': 'reference', 'metrics': {
            'n_poses': ctrl['n_poses'],
            'position_vs_active_mm': _mm(ctrl.get('mean_position_error_m')),
            'max_position_error_mm': _mm(ctrl.get('max_position_error_m')),
            'max_rotation_error_deg': None if 'max_rotation_error_deg' not in ctrl else round(ctrl['max_rotation_error_deg'], 3),
            'max_position_deviation_mm': _mm(ctrl['max_position_deviation_m'])}})

    metrics = {
        'schema_version': 2,
        'subsystem': 'tcp',
        'experiment_id': experiment_id,
        'title': title or ('Pivot calibration vs reference TCPs' + (' (synthetic)' if synthetic else '')),
        'date': today,
        'git_commit': commit,
        'validation_level': 'offline' if synthetic else 'hardware',
        'data_source': 'synthetic' if synthetic else 'robot',
        'hardware_validation': hardware_validation,
        'checks': checks,
        'dataset': ', '.join(_rel(p) for p in [poses_path, *validation_paths]),
        'methods': methods,
        'selected_method': None,
        'conclusion': '',
        'limitations': limitations,
    }
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    return result, metrics


def check_controller_fk(config_path, poses_path) -> dict:
    """FK consistency only (no pivot): T_tool0^-1 T_tool0_controller vs the active pendant TCP."""
    config = load_config(config_path)
    meta, R, t, controller = load_pose_set(poses_path)
    if controller is None:
        raise ValueError(f'{poses_path}: no controller poses recorded (controller_frame disabled or unavailable)')
    res = controller_consistency(R, t, controller, _active_reference(config, reference_tcps(config)))
    res['kinematics'] = (meta.get('kinematics') or {}).get('model', 'unknown')
    return res


def main_check(argv=None) -> None:
    ap = argparse.ArgumentParser(description='Check ROS FK (tool0) against the controller (tool0_controller).')
    ap.add_argument('--config', required=True, help='config.yaml with reference_tcps and active_tcp')
    ap.add_argument('--poses', required=True, help='pose file from flange_pose_recorder (any poses, no divot needed)')
    a = ap.parse_args(argv)
    r = check_controller_fk(a.config, a.poses)
    print(f"kinematics: {r['kinematics']}, poses with controller: {r['n_poses']}, active TCP: {r['active_tcp']}")
    print(f"controller TCP in tool0 (mm): {np.round(np.array(r['position_m']) * MM, 3)}")
    print(f"max deviation between poses: {r['max_position_deviation_m'] * MM:.3f} mm (configuration dependence)")
    if r['active_tcp']:
        print(f"vs {r['active_tcp']}: max position error {r['max_position_error_m'] * MM:.3f} mm, "
              f"max rotation error {r['max_rotation_error_deg']:.3f} deg -> {'CONSISTENT' if r['consistent'] else 'NOT CONSISTENT'} "
              f"(preliminary limits {r['limits']})")
    if 'hint' in r:
        print(f"hint: {r['hint']}")
    raise SystemExit(0 if r['consistent'] else 1)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True, help='experiment config.yaml (reference TCPs, pointer offset)')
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
    if metrics['checks'] is not None:
        print(f"hardware checks: {metrics['checks']} -> {metrics['hardware_validation']}")
    print(f"wrote {a.output_dir}/tcp_result.yaml, metrics.json, residuals.csv")


if __name__ == '__main__':
    main()
