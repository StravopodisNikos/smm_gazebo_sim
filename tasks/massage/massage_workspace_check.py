#!/usr/bin/env python3
"""Offline translational workspace screening for 3–6 DOF serial SMMs.

Reads synthesis spatial home twists [v;w], gst0, active_joint_names and,
preferably, the expanded URDF of the SAME structure/anatomy. All active joints
must be bounded revolute joints. No ROS commands or robot motion.

A PASS means sampled position IK, rank, conditioning and joint constraints
passed for one numerical continuation branch; it is not collision/contact,
orientation, approach, dynamic or global reachability validation.
"""
import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.optimize import least_squares, minimize
from scipy.spatial.transform import Rotation

VERSION = '2.0-ndof'


def hat(w):
    x, y, z = w
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def finite_vector(value, count, label):
    arr = np.asarray(value, dtype=float)
    if arr.shape != (count,) or not np.isfinite(arr).all():
        raise ValueError(f'{label}: expected {count} finite values')
    return arr


def read_yaml(path):
    obj = yaml.safe_load(path.read_text())
    if not isinstance(obj, dict):
        raise ValueError(f'Expected YAML mapping: {path}')
    return obj


class Kinematics:
    def __init__(self, directory):
        self.directory = Path(directory)
        data = read_yaml(self.directory / 'xi_ai_anat.yaml')
        matches = [re.fullmatch(r'xi_a(\d+)_0', str(k)) for k in data]
        if not all(matches):
            raise ValueError('Unexpected key in xi_ai_anat.yaml; expected xi_a0_0 ... xi_aN-1_0')
        indices = sorted(int(m.group(1)) for m in matches)
        self.n = len(indices)
        if self.n not in range(3, 7) or indices != list(range(self.n)):
            raise ValueError(f'Expected 3–6 contiguous zero-based active twists; got {indices}')
        self.S = np.array([finite_vector(data[f'xi_a{i}_0'], 6, f'xi_a{i}_0')
                           for i in range(self.n)])
        if not np.allclose(np.linalg.norm(self.S[:, 3:], axis=1), 1., atol=1e-5, rtol=0):
            raise ValueError('Expected unit revolute spatial screws in [v;w] order')
        if np.max(np.abs(np.sum(self.S[:, :3] * self.S[:, 3:], axis=1))) > 1e-5:
            raise ValueError('Nonzero screw pitch: expected pure revolute active joints')
        self.M = np.array(read_yaml(self.directory / 'gst0.yaml')['gst0'], dtype=float).reshape(4, 4)
        R = self.M[:3, :3]
        if (not np.isfinite(self.M).all() or not np.allclose(self.M[3], [0, 0, 0, 1])
                or not np.allclose(R.T @ R, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(R), 1., atol=1e-5)):
            raise ValueError('Invalid homogeneous gst0 transform')
        # Preserve the exported screw convention and values; same POE as V1.
        self.W = [hat(s[3:]) for s in self.S]
        self.W2 = [W @ W for W in self.W]
        names_file = self.directory / 'active_joint_names.yaml'
        self.names_exported = names_file.is_file()
        if self.names_exported:
            names = read_yaml(names_file)['active_joint_names']
            if (not isinstance(names, list) or len(names) != self.n
                    or any(not isinstance(x, str) or not x.strip() for x in names)
                    or len(set(names)) != self.n):
                raise ValueError('active_joint_names.yaml disagrees with active twist count or has invalid names')
            self.names = names
        else:
            self.names = [f'J{i+1}' for i in range(self.n)]

    def fk(self, q):
        q = finite_vector(q, self.n, 'joint vector')
        R = np.eye(3)
        p = np.zeros(3)
        cols = []
        for s, W, W2, theta in zip(self.S, self.W, self.W2, q):
            v, w = s[:3], s[3:]
            ws = R @ w
            cols.append((R @ v + np.cross(p, ws), ws))
            sn, cs = np.sin(theta), np.cos(theta)
            Ri = np.eye(3) + sn * W + (1-cs) * W2
            pi = (np.eye(3)*theta + (1-cs)*W + (theta-sn)*W2) @ v
            p = p + R @ pi
            R = R @ Ri
        tcp = p + R @ self.M[:3, 3]
        J = np.column_stack([v + np.cross(w, tcp) for v, w in cols])
        return tcp, J


def conditioning(J):
    sv = np.linalg.svd(J, compute_uv=False)
    rank = int(np.count_nonzero(sv > max(1e-12, sv[0] * 1e-9)))
    cond = float(sv[0] / sv[-1]) if rank == 3 else float('inf')
    return cond, rank, sv


def origin(joint):
    o = joint.find('origin')
    T = np.eye(4)
    if o is not None:
        T[:3, 3] = finite_vector(o.get('xyz', '0 0 0').split(), 3, 'URDF origin xyz')
        rpy = finite_vector(o.get('rpy', '0 0 0').split(), 3, 'URDF origin rpy')
        T[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    return T


def urdf_limits_and_check(args, kin):
    """Independent home-transform and home-screw check, in URDF chain order."""
    if not kin.names_exported:
        raise ValueError('--urdf requires active_joint_names.yaml from the same synthesis')
    root = ET.parse(args.urdf).getroot()
    if root.tag != 'robot':
        raise ValueError('--urdf requires expanded URDF, not SDF or unexpanded Xacro')
    links = {e.get('name') for e in root.findall('link')}
    joints = root.findall('joint')
    by_name = {j.get('name'): j for j in joints}
    by_child = {}
    for j in joints:
        child = j.find('child').get('link')
        if child in by_child:
            raise ValueError(f'URDF has multiple parents for {child}')
        by_child[child] = j
    roots = links - set(by_child)
    if len(roots) != 1:
        raise ValueError(f'Expected one URDF root; got {sorted(roots)}')
    base = args.base_link or next(iter(roots))
    if base not in links or args.tip_link not in links:
        raise ValueError(f'URDF does not contain base={base} and tip={args.tip_link}')
    chain = []
    cur = args.tip_link
    seen = set()
    while cur != base:
        if cur not in by_child or cur in seen:
            raise ValueError(f'No valid serial URDF chain {base} -> {args.tip_link}')
        seen.add(cur)
        j = by_child[cur]
        chain.append(j)
        cur = j.find('parent').get('link')
    chain.reverse()
    chain_active = [j.get('name') for j in chain if j.get('type') != 'fixed']
    if chain_active != kin.names:
        raise ValueError(f'URDF active chain order {chain_active} differs from YAML {kin.names}')
    lo, hi, vmax = [], [], []
    for name in kin.names:
        j = by_name[name]
        lim = j.find('limit')
        if j.get('type') != 'revolute' or lim is None or j.find('mimic') is not None:
            raise ValueError(f'{name}: expected independent bounded revolute joint')
        lo.append(float(lim.attrib['lower']))
        hi.append(float(lim.attrib['upper']))
        vmax.append(float(lim.attrib['velocity']))
    T = np.eye(4)
    screws = []
    for j in chain:
        T = T @ origin(j)
        if j.get('type') == 'fixed':
            continue
        axis = j.find('axis')
        local = finite_vector((axis.get('xyz', '1 0 0') if axis is not None else '1 0 0').split(), 3, 'URDF axis')
        norm = np.linalg.norm(local)
        if norm < 1e-12:
            raise ValueError(f'Zero URDF axis: {j.get("name")}')
        w = T[:3, :3] @ (local / norm)
        screws.append(np.r_[-np.cross(w, T[:3, 3]), w])
    home_err = float(np.linalg.norm(T[:3, 3] - kin.M[:3, 3]))
    rot_err = float(Rotation.from_matrix(T[:3, :3].T @ kin.M[:3, :3]).magnitude())
    screw_delta = np.array(screws) - kin.S
    v_err = float(np.max(np.linalg.norm(screw_delta[:, :3], axis=1)))
    w_err = float(np.max(np.linalg.norm(screw_delta[:, 3:], axis=1)))
    tol = args.model_check_tol
    meta = dict(base_link=base, tip_link=args.tip_link,
                home_position_difference_m=home_err, home_orientation_difference_rad=rot_err,
                max_linear_screw_difference_m=v_err, max_angular_screw_difference=w_err,
                tolerance=tol)
    print('URDF / synthesis consistency:', json.dumps(meta))
    if max(home_err, rot_err, v_err, w_err) > tol:
        raise ValueError('URDF and synthesis home model differ. Regenerate matching YAML/URDF '
                         'and check the extraction base/tip frames; see differences above.')
    return np.array(lo), np.array(hi), np.array(vmax), meta


def limits(args, kin):
    provided = [args.lower is not None, args.upper is not None, args.velocity_limits is not None]
    if args.urdf:
        if any(provided):
            raise ValueError('Use --urdf OR explicit joint limits, not both')
        lo, hi, vmax, check = urdf_limits_and_check(args, kin)
        source = str(args.urdf.resolve())
    elif all(provided):
        lo = finite_vector(args.lower, kin.n, '--lower')
        hi = finite_vector(args.upper, kin.n, '--upper')
        vmax = finite_vector(args.velocity_limits, kin.n, '--velocity-limits')
        source = 'manual explicit: verify against current URDF'
        check = None
    elif any(provided):
        raise ValueError('Provide all three: --lower, --upper, --velocity-limits')
    elif kin.n == 3:
        lo, hi, vmax = np.array([-2., -1.45, -1.45]), np.array([2., 1.45, 1.45]), np.full(3, 4.0841)
        source = 'legacy 3-DOF defaults: verify against current URDF'
        check = None
    else:
        raise ValueError(f'{kin.n}-DOF requires --urdf or all explicit N-element limit arrays; no guessed wrist limits')
    if not np.isfinite(np.r_[lo, hi, vmax]).all() or np.any(lo >= hi) or np.any(vmax <= 0):
        raise ValueError('Invalid joint position or velocity limits')
    return lo, hi, vmax, source, check


class IK:
    def __init__(self, kin, lo, hi, args):
        self.kin, self.args = kin, args
        self.center = (lo + hi) / 2
        self.scale = (hi - lo) / 2

    def residual(self, q, target):
        return self.kin.fk(q)[0] - target

    def quality(self, q, target):
        p, J = self.kin.fk(q)
        cond, rank, sv = conditioning(J)
        return float(np.linalg.norm(p-target)), cond, rank, sv

    def feasible(self, q, target):
        err, cond, rank, sv = self.quality(q, target)
        return (err * 1000 <= self.args.tol_mm and rank == 3
                and cond <= self.args.condition_limit
                and sv[-1] >= self.args.min_singular_value)

    def objective(self, q, reference, center_weight):
        d = (q-reference) / self.scale
        c = (q-self.center) / self.scale
        return .5 * float(d@d + center_weight * (c@c))

    def solve(self, target, start, reference, lo, hi, center_weight=0.):
        # Bounded position-only LS for nonredundant arm. Redundant arm uses
        # constrained projection: exactly satisfy position, minimize motion.
        start = np.clip(start, lo, hi)
        if self.kin.n == 3:
            r = least_squares(lambda q: self.residual(q, target), start,
                              jac=lambda q: self.kin.fk(q)[1], bounds=(lo, hi),
                              ftol=1e-10, xtol=1e-10, gtol=1e-11, max_nfev=100)
            return r.x
        def objective(q):
            return self.objective(q, reference, center_weight)
        def gradient(q):
            return ((q-reference) + center_weight*(q-self.center)) / self.scale**2
        # Scale equality residuals for numerical conditioning (m -> decimeters).
        con = {'type': 'eq', 'fun': lambda q: 10*self.residual(q, target),
               'jac': lambda q: 10*self.kin.fk(q)[1]}
        def projection(q0):
            r = minimize(objective, q0, jac=gradient, constraints=[con],
                         bounds=list(zip(lo, hi)), method='SLSQP',
                         options={'ftol': 1e-12, 'maxiter': 80, 'disp': False})
            return np.clip(r.x, lo, hi)
        q = projection(start)
        # Independently check the resulting position/rank/condition; a solver
        # success flag alone is insufficient. Prefer tight equality accuracy.
        if self.feasible(q, target) and np.linalg.norm(self.residual(q, target)) < 1e-8:
            return q
        # Restore feasibility from a bounded least-squares solve when needed.
        r = least_squares(lambda x: self.residual(x, target), q,
                          jac=lambda x: self.kin.fk(x)[1], bounds=(lo, hi),
                          ftol=1e-10, xtol=1e-10, gtol=1e-11, max_nfev=100)
        q2 = projection(r.x)
        choices = [q, r.x, q2]
        good = [x for x in choices if self.feasible(x, target)]
        if good:
            # Prefer accurate equality solutions, then proximity/centering.
            tight = [x for x in good if np.linalg.norm(self.residual(x, target)) < 1e-8]
            return min(tight or good, key=objective)
        return min(choices, key=lambda x: np.linalg.norm(self.residual(x, target)))

    def first(self, target, seed, lo, hi):
        # Reproducible bounded multistart, not 3**N exhaustive enumeration.
        starts = [np.clip(seed, lo, hi)]
        if self.kin.n == 3:
            starts += [np.array(x) for x in itertools.product(*[
                np.linspace(a+.05*(b-a), b-.05*(b-a), 3) for a,b in zip(lo,hi)])]
        else:
            starts.append((lo+hi)/2)
        rng = np.random.default_rng(self.args.random_seed)
        while len(starts) < self.args.multistart:
            starts.append(lo + (hi-lo)*rng.uniform(.05, .95, self.kin.n))
        starts = starts[:self.args.multistart]
        weight = self.args.center_weight if self.kin.n > 3 else 0.
        candidates = [self.solve(target, s, seed, lo, hi, weight) for s in starts]
        good = [q for q in candidates if self.feasible(q, target)]
        if good:
            return min(good, key=lambda q: self.objective(q, seed, weight)), len(good), len(starts)
        return min(candidates, key=lambda q: np.linalg.norm(self.residual(q, target))), 0, len(starts)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data-dir', type=Path, required=True)
    ap.add_argument('--path', type=Path, default=Path('results/geometry/surface_path.csv'))
    ap.add_argument('--urdf', type=Path, help='Expanded current URDF; verifies joint order, home FK and screws')
    ap.add_argument('--base-link', help='Synthesis extraction base; default URDF root')
    ap.add_argument('--tip-link', default='tcp')
    ap.add_argument('--model-check-tol', type=float, default=1e-4,
                    help='Absolute URDF/YAML agreement tolerance for home pose and screw components')
    ap.add_argument('--lower', nargs='+', type=float)
    ap.add_argument('--upper', nargs='+', type=float)
    ap.add_argument('--velocity-limits', nargs='+', type=float)
    ap.add_argument('--seed', nargs='+', type=float, help='N-element first IK seed; default zero')
    ap.add_argument('--mode', choices=['surface', 'hover'], default='surface')
    ap.add_argument('--tcp-offset-m', type=float, default=0., help='Additional outward offset; only use a verified spherical TCP-center offset')
    ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--tol-mm', type=float, default=.1)
    ap.add_argument('--condition-limit', type=float, default=100.)
    ap.add_argument('--min-singular-value', type=float, default=0., help='Optional absolute translational singular-value floor [m/rad]')
    ap.add_argument('--joint-margin-rad', type=float, default=.05)
    ap.add_argument('--max-joint-step-rad', type=float, default=.15)
    ap.add_argument('--multistart', type=int, default=28, help='Maximum initial IK candidates')
    ap.add_argument('--random-seed', type=int, default=42)
    ap.add_argument('--center-weight', type=float, default=.02, help='Redundant first-point objective: soft joint centering weight; subsequent points minimize step')
    ap.add_argument('--out', type=Path, default=Path('results/workspace'))
    a = ap.parse_args(argv)
    numbers = [a.tcp_offset_m,a.tol_mm,a.condition_limit,a.joint_margin_rad,a.max_joint_step_rad,
               a.min_singular_value,a.model_check_tol,a.center_weight]
    if (not np.isfinite(numbers).all() or a.tcp_offset_m < 0 or a.tol_mm <= 0 or a.condition_limit <= 1
            or a.joint_margin_rad < 0 or a.max_joint_step_rad <= 0 or a.min_singular_value < 0
            or a.model_check_tol <= 0 or a.center_weight < 0 or a.stride < 1
            or not 1 <= a.multistart <= 512 or a.random_seed < 0):
        ap.error('Invalid screening parameters')
    kin = Kinematics(a.data_dir)
    lo, hi, vmax, limit_source, model_check = limits(a, kin)
    seed = np.zeros(kin.n) if a.seed is None else finite_vector(a.seed, kin.n, '--seed')
    # Margin is enforced inside the IK, rather than only diagnosed afterwards.
    low, high = lo + a.joint_margin_rad, hi - a.joint_margin_rad
    if np.any(low >= high):
        raise ValueError('Joint margin leaves no feasible interval')
    data = np.atleast_1d(np.genfromtxt(a.path, delimiter=',', names=True))
    if len(data) < 2:
        raise ValueError('At least two path samples required')
    times = data['time_s']
    p = np.column_stack([data[f'{a.mode}_{x}_m'] for x in 'xyz'])
    normals = np.column_stack([data[f'normal_{x}'] for x in 'xyz'])
    if (not np.isfinite(np.c_[times,p,normals]).all() or np.any(np.diff(times)<=0)
            or not np.allclose(np.linalg.norm(normals,axis=1),1.,atol=1e-5)):
        raise ValueError('Invalid path time, positions or normals')
    p = p + a.tcp_offset_m * normals
    ids = np.unique(np.r_[np.arange(0,len(times),a.stride),len(times)-1])
    times, p = times[ids], p[ids]
    home, J0 = kin.fk(np.zeros(kin.n))
    print(f'Detected DOF: {kin.n}; position task: 3; nominal redundancy: {kin.n-3}')
    print('Home TCP [m]:', home, 'condition:', conditioning(J0)[0])
    print('Joint limits:', list(zip(kin.names,lo,hi)))
    print('Joint limits source:', limit_source)
    if not kin.names_exported:
        print('WARNING: active_joint_names.yaml not found; using placeholder names')
    ik = IK(kin, lo, hi, a)
    first, feasible_starts, total_starts = ik.first(p[0], seed, low, high)
    print('First point IK residual [mm]:', np.linalg.norm(ik.residual(first,p[0]))*1000,
          'q [rad]:', first, f'({feasible_starts}/{total_starts} feasible initial candidates)')
    rows = []
    q_history, qdot_history, errors, conditions, margins, svmins, ranks = [], [], [], [], [], [], []
    failed = []
    previous = first
    for i, (t, target) in enumerate(zip(times,p)):
        if i == 0:
            q = first
        else:
            dt = t-times[i-1]
            # Constrain local continuation by joint step AND discrete velocity.
            step = np.minimum(a.max_joint_step_rad, vmax*dt)
            local_lo = np.maximum(low, previous-step)
            local_hi = np.minimum(high, previous+step)
            q = ik.solve(target, previous, previous, local_lo, local_hi)
        actual, J = kin.fk(q)
        cond, rank, sv = conditioning(J)
        err = float(np.linalg.norm(actual-target)*1000)
        margin = float(np.min(np.minimum(q-lo,hi-q)))
        dq = q-previous if i else np.zeros(kin.n)
        qdot = dq/(t-times[i-1]) if i else np.zeros(kin.n)
        max_step = float(np.max(np.abs(dq)))
        reasons = []
        if err > a.tol_mm: reasons.append('position_residual')
        if rank < 3: reasons.append('rank_deficient')
        if cond > a.condition_limit: reasons.append('condition')
        if sv[-1] < a.min_singular_value: reasons.append('singular_value_floor')
        if margin < a.joint_margin_rad-1e-9: reasons.append('joint_margin')
        if max_step > a.max_joint_step_rad+1e-9: reasons.append('joint_step')
        if np.any(np.abs(qdot)>vmax+1e-8): reasons.append('joint_velocity')
        if reasons: failed.append((i,reasons))
        rows.append([t,*target,*actual,*q,*qdot,err,cond,margin,max_step,int(not reasons),
                     rank,*sv,';'.join(reasons)])
        q_history.append(q); qdot_history.append(qdot); errors.append(err)
        conditions.append(cond); margins.append(margin); svmins.append(float(sv[-1])); ranks.append(rank)
        # If a sample fails, continue from its bounded candidate; report all
        # failures and do not claim a feasible trajectory across that gap.
        previous = q
    a.out.mkdir(parents=True,exist_ok=True)
    columns = (['time_s']+[f'{prefix}_{axis}_m' for prefix in ['target','fk'] for axis in 'xyz']
               +[f'q{i+1}_rad' for i in range(kin.n)]+[f'qd{i+1}_rad_s' for i in range(kin.n)]
               +['ik_residual_mm','condition','min_joint_margin_rad','max_joint_step_rad','pass',
                 'jacobian_rank','sigma1_m_per_rad','sigma2_m_per_rad','sigma3_m_per_rad','failure_reasons'])
    with (a.out/'workspace.csv').open('w',newline='') as f:
        w = csv.writer(f); w.writerow(columns); w.writerows(rows)
    q_arr, qd_arr = np.asarray(q_history), np.asarray(qdot_history)
    joint_margins = np.min(np.minimum(q_arr-lo,hi-q_arr),axis=0)
    files = [a.data_dir/'xi_ai_anat.yaml',a.data_dir/'gst0.yaml',a.path]
    if kin.names_exported: files.append(a.data_dir/'active_joint_names.yaml')
    if a.urdf: files.append(a.urdf)
    reason_counts = {}
    for _, reasons in failed:
        for reason in reasons: reason_counts[reason] = reason_counts.get(reason,0)+1
    summary = dict(script_version=VERSION, dof=kin.n, task_dimension=3, nominal_redundancy=kin.n-3,
                   mode=a.mode,tcp_offset_m=a.tcp_offset_m,joint_names=kin.names,
                   joint_limits_source=limit_source,urdf_model_check=model_check,
                   joint_lower_rad=lo.tolist(),joint_upper_rad=hi.tolist(),velocity_limits_rad_s=vmax.tolist(),
                   input_sha256={str(x.resolve()):sha256(x) for x in files},
                   samples=len(rows),original_samples=len(data),stride=a.stride,failed_samples=len(failed),
                   first_failed_time_s=float(times[failed[0][0]]) if failed else None,
                   first_failure_reasons=failed[0][1] if failed else [],failure_counts=reason_counts,
                   max_residual_mm=max(errors),max_condition=max(conditions) if np.isfinite(conditions).all() else None,
                   min_jacobian_rank=min(ranks),min_singular_value_m_per_rad=min(svmins),
                   min_joint_margin_rad=min(margins),min_joint_margin_per_joint_rad=joint_margins.tolist(),
                   closest_joint_to_limit=kin.names[int(np.argmin(joint_margins))],
                   peak_joint_velocity_rad_s=np.max(np.abs(qd_arr),axis=0).tolist(),
                   first_q_rad=q_arr[0].tolist(),last_q_rad=q_arr[-1].tolist(),
                   initial_feasible_candidates=feasible_starts,initial_total_candidates=total_starts,
                   ik_method='bounded LS' if kin.n==3 else 'bounded equality-constrained SLSQP with LS fallback',
                   thresholds=dict(tol_mm=a.tol_mm,condition_limit=a.condition_limit,
                                   min_singular_value_m_per_rad=a.min_singular_value,
                                   joint_margin_rad=a.joint_margin_rad,max_joint_step_rad=a.max_joint_step_rad),
                   result='FAIL' if failed else 'PASS',
                   warning='Sampled translational IK only; no orientation, collision, contact, dynamics or approach validation. Assumes fixed synthesis base equals path world. Joint velocities are finite differences, with first sample zero (not approach). Numerical failure does not prove global unreachability; redundancy search is local. Do not execute this CSV directly.')
    (a.out/'workspace.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    print(json.dumps(summary,indent=2,allow_nan=False))
    return int(bool(failed))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, TypeError, ET.ParseError) as exc:
        sys.exit(f'ERROR: {exc}')
