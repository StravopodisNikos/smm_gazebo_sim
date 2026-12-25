#!/usr/bin/env python3
"""Find a nearby straight-in-local-XY ellipsoid stroke for the current 3-DOF SMM.

Offline coarse screening only. No ROS, Gazebo or robot commands. Reuses M04
kinematics/IK and URDF/tool checks. A SCAN_PASS is NOT a contact/approach plan
PASS: run the existing dense planners and M09/M10 preflight afterward.
The original path and all generated synthesis YAML remain untouched.
"""
import argparse
import csv
import itertools
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from massage_contact_plan import (
    Kinematics, IK, conditioning, urdf_limits_and_check,
    chain_names, get_tool_geometry, read_path,
)
from massage_workspace_check import sha256


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data-dir', type=Path, required=True)
    ap.add_argument('--urdf', type=Path, required=True)
    ap.add_argument('--path', type=Path, required=True, help='Original benchmark surface CSV')
    ap.add_argument('--out', type=Path, required=True, help='Separate candidate geometry directory')
    ap.add_argument('--seed', nargs=3, type=float, default=[0., 0., 0.])
    ap.add_argument('--grid-mm', type=float, default=20.)
    ap.add_argument('--search-radius-mm', type=float, default=160.)
    ap.add_argument('--stroke-scale', type=float, default=1., help='1 preserves projected length; <1 shortens it')
    ap.add_argument('--coarse-samples', type=int, default=9)
    ap.add_argument('--seed-count', type=int, default=4, help='Bounded deterministic start seeds (2..29)')
    ap.add_argument('--clearance', type=float, default=.020)
    ap.add_argument('--tol-mm', type=float, default=.1)
    ap.add_argument('--joint-margin-rad', type=float, default=.05)
    ap.add_argument('--condition-limit', type=float, default=100.)
    a = ap.parse_args()
    pars = [a.grid_mm, a.search_radius_mm, a.stroke_scale, a.clearance,
            a.tol_mm, a.joint_margin_rad, a.condition_limit, *a.seed]
    if (not np.isfinite(pars).all() or a.grid_mm <= 0 or a.search_radius_mm < 0
        or not 0 < a.stroke_scale <= 1 or a.clearance <= 0 or a.tol_mm <= 0
        or a.joint_margin_rad <= 0 or a.condition_limit <= 1
        or a.coarse_samples < 3 or not 2 <= a.seed_count <= 29
        or a.search_radius_mm / a.grid_mm > 30):
        ap.error('Invalid scan parameters')
    if a.out.resolve() == a.path.parent.resolve():
        ap.error('Use a separate --out directory; never overwrite the benchmark path.')
    a.base_link = None
    a.tip_link = 'tcp'
    a.tool_link = 'massage_tool'
    a.marker_link = 'tcp_contact_link'
    a.model_check_tol = 1e-4
    a.min_singular_value = 0.
    a.center_weight = .02
    a.random_seed = 42
    a.multistart = 28

    root = ET.parse(a.urdf).getroot()
    tcp, center = Kinematics(a.data_dir), Kinematics(a.data_dir)
    if tcp.n != 3:
        raise ValueError('This scanner is only for the existing 3-DOF massage planner.')
    roots = {l.get('name') for l in root.findall('link')} - {j.find('child').get('link') for j in root.findall('joint')}
    if len(roots) != 1:
        raise ValueError('Expected exactly one URDF root.')
    a.base_link = next(iter(roots))
    if not tcp.names_exported:
        tcp.names = chain_names(root, a.base_link, a.tip_link)
        tcp.names_exported = True  # URDF home/screw comparison still required.
    lo, hi, vmax, model_check = urdf_limits_and_check(a, tcp)
    low, high = lo + a.joint_margin_rad, hi - a.joint_margin_rad
    if not np.isfinite(np.r_[low, high, vmax]).all() or np.any(low >= high) or np.any(vmax <= 0):
        raise ValueError('Invalid screened joint intervals or velocity limits.')
    radius, offset = get_tool_geometry(root, a)
    center.M[:3, 3] += center.M[:3, :3] @ offset
    ik = IK(center, lo, hi, a)

    t, p_orig, _ = read_path(a.path)
    meta = json.loads(a.path.with_name('geometry.json').read_text())
    radii = np.asarray(meta['radii_m'], float)
    T = np.asarray(meta['world_from_ellipsoid'], float)
    R = T[:3, :3]
    xy = ((p_orig - T[:3, 3]) @ R)[:, :2]
    xy0, delta_orig = xy[0], xy[-1] - xy[0]
    if np.linalg.norm(delta_orig) <= 1e-8:
        raise ValueError('Original projected stroke length is zero.')
    frac = ((xy - xy0) @ delta_orig) / (delta_orig @ delta_orig)
    if not np.allclose(xy, xy0 + frac[:, None] * delta_orig, atol=1e-8, rtol=0) or np.any(np.diff(frac) < -1e-8):
        raise ValueError('Expected the M01 straight monotonic local-XY stroke.')
    duration = float(t[-1])
    u = t / duration
    if not np.allclose(frac, 10*u**3-15*u**4+6*u**5, atol=1e-7, rtol=0):
        raise ValueError('Expected original M01 quintic timing.')
    force = float(meta['normal_force_N'])
    if not np.isfinite(force) or force <= 0:
        raise ValueError('Invalid original force reference.')
    delta = a.stroke_scale * delta_orig

    def surface(start, s):
        local_xy = start + np.asarray(s)[:, None] * delta
        H = 1 - np.sum((local_xy / radii[:2])**2, axis=1)
        if np.any(H <= .05):  # Same rim exclusion as the original generator.
            return None
        local = np.column_stack((local_xy, radii[2]*np.sqrt(H)))
        n = local / radii**2
        n /= np.linalg.norm(n, axis=1)[:, None]
        return local @ R.T + T[:3, 3], n @ R.T, local

    def quality(q, goal):
        cp, Jc = center.fk(q)
        _, Jt = tcp.fk(q)
        kc, rc, _ = conditioning(Jc)
        kt, rt, _ = conditioning(Jt)
        err = 1000*float(np.linalg.norm(cp-goal))
        margin = float(np.min(np.minimum(q-lo, hi-q)))
        signs = (np.sign(np.linalg.det(Jc)), np.sign(np.linalg.det(Jt)))
        valid = (err <= a.tol_mm and rc == rt == 3 and max(kc, kt) <= a.condition_limit
                 and margin >= a.joint_margin_rad - 1e-9)
        return valid, err, max(kc, kt), margin, signs

    def solve(goal, seed):
        return ik.solve(goal, seed, seed, low, high)

    # The first seed is the operator-supplied closest failed IK q. Also try
    # alternate branches, deterministically, without editing joint limits.
    seed0 = np.clip(np.asarray(a.seed), low, high)
    seed_list = [seed0, np.clip(np.zeros(3), low, high),
                 np.clip(seed0 * [1, 1, -1], low, high),
                 np.clip(seed0 * [-1, -1, 1], low, high)]
    seed_list += [np.asarray(q) for q in itertools.product(*[
        np.linspace(l+.05*(h-l), h-.05*(h-l), 3) for l,h in zip(low, high)])]
    seeds = []
    for q in seed_list:
        if not any(np.linalg.norm(q-old)<1e-8 for old in seeds):
            seeds.append(q)
        if len(seeds) >= a.seed_count:
            break

    def trace(goals, initial, signs, stats):
        q = initial.copy()
        for goal in goals:
            q = solve(goal, q)
            valid, err, cond, margin, sg = quality(q, goal)
            if not valid or sg != signs:
                return None
            stats['max_center_residual_mm'] = max(stats['max_center_residual_mm'], err)
            stats['max_condition'] = max(stats['max_condition'], cond)
            stats['min_joint_margin_rad'] = min(stats['min_joint_margin_rad'], margin)
        return q

    nr = int(np.floor(a.search_radius_mm/a.grid_mm+1e-9))
    shifts = [np.array([i,j])*a.grid_mm/1000 for i,j in itertools.product(range(-nr,nr+1), repeat=2)
              if np.hypot(i,j)*a.grid_mm <= a.search_radius_mm+1e-9]
    # Nearness is the local XY translation norm. Equal-distance ties prioritize
    # negative Y/X (not a reachability assumption, just deterministic ordering).
    shifts.sort(key=lambda d: (round(float(d@d), 12), d[1], d[0]))
    print(f'Scanning {len(shifts)} XY offsets, {len(seeds)} seeds, {a.coarse_samples} knots/stage; stroke scale {a.stroke_scale:g}', flush=True)
    print('Original start local XY:', xy0, '; displacement:', delta_orig, flush=True)
    selected = None
    counts = dict(candidates=0, rim_excluded=0, first_hover_feasible=0, coarse_failed=0)
    best_error = float('inf')
    coarse_s = np.linspace(0, 1, a.coarse_samples)
    for idx, shift in enumerate(shifts, 1):
        start = xy0 + shift
        geo = surface(start, coarse_s)
        if geo is None:
            counts['rim_excluded'] += 1
            continue
        counts['candidates'] += 1
        p, n, _ = geo
        hover = p + (radius+a.clearance)*n
        contact = p + radius*n
        initial_solutions = []
        for seed in seeds:
            q0 = solve(hover[0], seed)
            valid, err, cond, margin, signs = quality(q0, hover[0])
            best_error = min(best_error, err)
            if not valid or any(np.linalg.norm(q0-old)<1e-5 for old in initial_solutions):
                continue
            initial_solutions.append(q0)
            stats = dict(max_center_residual_mm=err, max_condition=cond, min_joint_margin_rad=margin)
            # Independent hover stroke, then descent from its original start,
            # followed by contact stroke. Include both real Jacobians.
            if trace(hover[1:], q0, signs, stats) is None:
                continue
            desc_goals = p[0] + (radius+a.clearance*(1-coarse_s[1:, None]))*n[0]
            qc = trace(desc_goals, q0, signs, stats)
            if qc is None or trace(contact[1:], qc, signs, stats) is None:
                continue
            selected = (start, shift, q0, stats)
            break
        if initial_solutions:
            counts['first_hover_feasible'] += 1
        if selected is not None:
            break
        counts['coarse_failed'] += 1
        if idx % 10 == 0:
            print(f'  scanned grid {idx}/{len(shifts)}, best first-hover residual {best_error:.2f} mm', flush=True)

    a.out.mkdir(parents=True, exist_ok=True)
    inputs = [a.urdf, a.path, a.path.with_name('geometry.json'), a.data_dir/'gst0.yaml', a.data_dir/'xi_ai_anat.yaml']
    names = a.data_dir/'active_joint_names.yaml'
    if names.exists():
        inputs.append(names)
    result = dict(result='SCAN_PASS' if selected else 'SCAN_FAIL', counts=counts,
                  best_initial_hover_residual_mm=best_error if np.isfinite(best_error) else None,
                  search_radius_mm=a.search_radius_mm, grid_mm=a.grid_mm,
                  stroke_scale=a.stroke_scale, coarse_samples=a.coarse_samples,
                  seed_count=len(seeds), tolerance_mm=a.tol_mm,
                  condition_limit=a.condition_limit, joint_margin_rad=a.joint_margin_rad,
                  input_sha256={str(x.resolve()):sha256(x) for x in inputs},
                  urdf_model_check=model_check,
                  warning='Coarse sample IK only; no velocity/time, collision, full normal corridor, approach or dynamics certification.')
    if selected is None:
        (a.out/'surface_scan.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        print(json.dumps(result, indent=2), flush=True)
        print('SCAN_FAIL: no new geometry written. If old candidate files exist, DO NOT use them as this scan result. Try a finer grid, different seeds or explicit shorter stroke.', flush=True)
        return 1

    start, shift, q0, stats = selected
    p, n, local = surface(start, frac)
    ds_dt = (30*u**2-60*u**3+30*u**4)/duration
    vd = ds_dt[:, None]*delta
    vz = -(radii[2]**2 / local[:,2])*np.sum(local[:,:2]*vd/radii[:2]**2, axis=1)
    velocity = np.column_stack((vd,vz)) @ R.T
    hover_geom = p + a.clearance*n  # Only surface offset, consistent with M01 CSV.
    columns = ['time_s'] + [f'{prefix}_{axis}{suffix}' for prefix,suffix in
        [('surface','_m'),('normal',''),('surface_velocity','_m_s'),('hover','_m'),('desired_reaction','_N')] for axis in 'xyz']
    with (a.out/'surface_path.csv').open('w',newline='') as fp:
        w = csv.writer(fp); w.writerow(columns)
        w.writerows(np.column_stack((t,p,n,velocity,hover_geom,force*n)))
    result.update(local_start_xy_m=start.tolist(), local_end_xy_m=(start+delta).tolist(),
                  local_shift_xy_m=shift.tolist(), local_shift_norm_mm=1000*float(np.linalg.norm(shift)),
                  seed_q_rad=q0.tolist(), coarse_metrics=stats)
    geom = dict(meta)
    geom.update(local_x_travel_m=float(-delta[0]), local_y_travel_m=float(delta[1]),
                projected_stroke_length_m=float(np.linalg.norm(delta)), duration_s=duration,
                clearance_m=a.clearance, surface_start_m=p[0].tolist(), surface_end_m=p[-1].tolist(),
                surface_arc_length_m=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()),
                maximum_surface_speed_m_s=float(np.linalg.norm(velocity,axis=1).max()), samples=len(t),
                source_surface_path=str(a.path.resolve()), surface_scan_shift_xy_m=shift.tolist(),
                warning='Geometry only. Run dense contact planning and full approach/corridor screening; do not execute CSV as references.')
    (a.out/'geometry.json').write_text(json.dumps(geom, indent=2, allow_nan=False)+'\n')
    (a.out/'surface_scan.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(result, indent=2), flush=True)
    print('SCAN_PASS: run massage_contact_plan.py with --path', a.out/'surface_path.csv',
          '--seed', ' '.join(f'{v:.12g}' for v in q0), flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as e:
        print('ERROR:', e, file=sys.stderr)
        sys.exit(1)
