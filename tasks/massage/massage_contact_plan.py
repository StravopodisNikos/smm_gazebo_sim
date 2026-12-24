#!/usr/bin/env python3
"""M0.4: offline sphere-center IK and analytical TCP reference generation.

Run alongside massage_workspace_check.py (v2.0-ndof). Requires NumPy,
SciPy, PyYAML. Reads actual expanded URDF, current synthesis YAMLs,
surface_path.csv and its geometry.json. No ROS imports or commands.
Outputs geometry/IK screening only, NOT an executable/contact-safe trajectory.

For this first massage experiment, only 3 independently actuated
revolute joints are supported. The imported workspace checker remains N-DOF.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from massage_workspace_check import Kinematics, IK, conditioning, origin, urdf_limits_and_check


def fixed_transform(root, parent, child):
    """URDF fixed transform from ancestor parent to descendant child."""
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    T = np.eye(4)
    seen = set()
    while child != parent:
        if child in seen or child not in by_child:
            raise ValueError(f'No fixed chain {parent} -> {child}')
        seen.add(child)
        j = by_child[child]
        if j.get('type') != 'fixed':
            raise ValueError(f'Nonfixed joint between tool and TCP: {j.get("name")}')
        T = origin(j) @ T
        child = j.find('parent').get('link')
    return T


def get_tool_geometry(root, args):
    tool = root.find(f'link[@name="{args.tool_link}"]')
    marker = root.find(f'link[@name="{args.marker_link}"]')
    if tool is None:
        raise ValueError('Physical massage tool link not found in expanded URDF')
    if marker is None:
        raise ValueError('TCP marker link missing; verify the current 3-DOF Xacro')
    if marker.findall('collision'):
        raise ValueError('TCP marker still has collision geometry. Use the small non-colliding marker before planning.')
    T_tool_tcp = fixed_transform(root, args.tool_link, args.tip_link)
    T_tool_marker = fixed_transform(root, args.tool_link, args.marker_link)
    if not np.allclose(T_tool_marker, T_tool_tcp, atol=1e-6):
        raise ValueError('TCP marker and analytical TCP frames are not coincident')
    collisions = tool.findall('collision')
    if len(collisions) != 1:
        raise ValueError('Expected exactly one physical massage tool collision sphere')
    collision = collisions[0]
    sphere = collision.find('geometry/sphere')
    if sphere is None:
        raise ValueError('Physical massage tool collision is not a sphere')
    radius = float(sphere.attrib['radius'])
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError('Invalid collision radius')
    # Express sphere center in the analytical TCP coordinates.
    T_tc = np.linalg.inv(T_tool_tcp) @ origin(collision)
    return radius, T_tc[:3, 3]


def chain_names(root, base, tip):
    """Derive active chain names if old synthesis does not export them.
    urdf_limits_and_check still verifies numerical home pose and all screws.
    """
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    names = []
    seen = set()
    while tip != base:
        if tip in seen or tip not in by_child:
            raise ValueError('Invalid URDF chain to analytical TCP')
        seen.add(tip)
        j = by_child[tip]
        if j.get('type') != 'fixed':
            names.append(j.get('name'))
        tip = j.find('parent').get('link')
    return names[::-1]


def tcp_rotation(kin, q):
    R = np.eye(3)
    for s, theta in zip(kin.S, q):
        R = R @ Rotation.from_rotvec(s[3:] * theta).as_matrix()
    return R @ kin.M[:3, :3]


def read_path(path):
    meta = json.loads(path.with_name('geometry.json').read_text())
    a = np.asarray(meta['radii_m'], float)
    T = np.asarray(meta['world_from_ellipsoid'], float)
    if (a.shape != (3,) or not np.isfinite(a).all() or np.any(a <= 0)
            or T.shape != (4,4) or not np.isfinite(T).all()
            or not np.allclose(T[3], [0,0,0,1])
            or not np.allclose(T[:3,:3].T @ T[:3,:3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(T[:3,:3]), 1)):
        raise ValueError('Invalid geometry.json ellipsoid pose/radii')
    d = np.atleast_1d(np.genfromtxt(path, names=True, delimiter=','))
    t = d['time_s']
    p = np.column_stack([d[f'surface_{x}_m'] for x in 'xyz'])
    n = np.column_stack([d[f'normal_{x}'] for x in 'xyz'])
    local = (p-T[:3,3]) @ T[:3,:3]
    norm_ref = (local / a**2) @ T[:3,:3].T
    norm_ref /= np.linalg.norm(norm_ref, axis=1)[:,None]
    if (len(t) < 2 or not np.isfinite(np.c_[t,p,n]).all() or abs(t[0]) > 1e-9
            or np.any(np.diff(t) <= 0) or not np.allclose(np.sum((local/a)**2,axis=1),1,atol=1e-6)
            or not np.allclose(norm_ref,n,atol=1e-6) or np.any(local[:,2] <= 0)):
        raise ValueError('CSV does not match the upper surface and normals in geometry.json')
    return t, p, n


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data-dir', type=Path, required=True)
    ap.add_argument('--urdf', type=Path, required=True)
    ap.add_argument('--path', type=Path, default=Path('results/geometry/surface_path.csv'))
    ap.add_argument('--out', type=Path, default=Path('results/contact_plan'))
    ap.add_argument('--base-link', help='Synthesis base, defaults to URDF root; must coincide with world')
    ap.add_argument('--tip-link', default='tcp')
    ap.add_argument('--tool-link', default='massage_tool')
    ap.add_argument('--marker-link', default='tcp_contact_link')
    ap.add_argument('--clearance', type=float, default=.020)
    ap.add_argument('--descent-duration', type=float, default=5.)
    ap.add_argument('--condition-limit', type=float, default=100.)
    ap.add_argument('--joint-margin-rad', type=float, default=.05)
    ap.add_argument('--tol-mm', type=float, default=.1)
    ap.add_argument('--max-joint-step-rad', type=float, default=.15)
    ap.add_argument('--model-check-tol', type=float, default=1e-4)
    ap.add_argument('--seed', type=float,nargs=3,default=[0.,0.,0.])
    ap.add_argument('--plot', action='store_true')
    a = ap.parse_args()
    values = [a.clearance,a.descent_duration,a.condition_limit,a.joint_margin_rad,a.tol_mm,
              a.max_joint_step_rad,a.model_check_tol,*a.seed]
    if (not np.isfinite(values).all() or min(values[:2]) <= 0 or a.condition_limit <= 1
            or a.joint_margin_rad <= 0 or min(a.tol_mm,a.max_joint_step_rad,a.model_check_tol)<=0):
        ap.error('Invalid planning parameters')
    a.min_singular_value = 0.
    a.center_weight = .02
    a.multistart = 28
    a.random_seed = 42

    root = ET.parse(a.urdf).getroot()
    if root.tag != 'robot':
        raise ValueError('Pass expanded URDF, not a Xacro or SDF')
    roots = {l.get('name') for l in root.findall('link')} - {j.find('child').get('link') for j in root.findall('joint')}
    if len(roots) != 1:
        raise ValueError('Expected one URDF root')
    if a.base_link is None:
        a.base_link = next(iter(roots))
    tcp = Kinematics(a.data_dir)
    center = Kinematics(a.data_dir)
    if tcp.n != 3:
        raise ValueError('This contact planner is currently restricted to the 3-DOF massage task')
    exported = tcp.names_exported
    if not exported:
        tcp.names = chain_names(root,a.base_link,a.tip_link)
        tcp.names_exported = True  # Numeric comparison below still validates the order.
    lo, hi, vmax, model_check = urdf_limits_and_check(a,tcp)
    if not np.isfinite(np.r_[lo,hi,vmax]).all() or np.any(lo>=hi) or np.any(vmax<=0):
        raise ValueError('Invalid joint limits')
    low, high = lo+a.joint_margin_rad,hi-a.joint_margin_rad
    if np.any(low >= high):
        raise ValueError('Joint margin leaves no valid joint interval')
    radius, offset = get_tool_geometry(root,a)
    center.M[:3,3] += center.M[:3,:3] @ offset
    print('Sphere radius [m]:',radius,'; offset in analytical TCP [m]:',offset)
    print('Joint order:',tcp.names)
    print('Home analytical TCP [m]:',tcp.fk(np.zeros(3))[0])
    t,p,n = read_path(a.path)
    hover = p + (radius+a.clearance)*n
    contact = p + radius*n
    ik = IK(center,lo,hi,a)
    # First point multistart: center and analytical TCP must both be well conditioned.
    first, count, total = ik.first(hover[0],np.asarray(a.seed),low,high)
    print('Initial hover q [rad]:',first,'; feasible center IK starts:',count,'/',total)

    def plan(label, times, points, surf, normals, start):
        rows = []
        prev = start.copy()
        bad = []
        qc = []
        qd = []
        errs = []
        condc = []
        condt = []
        margins = []
        for i,(time,target,ps,normal) in enumerate(zip(times,points,surf,normals)):
            if i:
                dt=times[i]-times[i-1]
                diff=np.minimum(vmax*dt,a.max_joint_step_rad)
                q=ik.solve(target,prev,prev,np.maximum(low,prev-diff),np.minimum(high,prev+diff))
                vel=(q-prev)/dt
            else:
                q=prev.copy()
                vel=np.zeros(3)
            c,Jc=center.fk(q)
            pt,Jt=tcp.fk(q)
            R=tcp_rotation(tcp,q)
            quat=Rotation.from_matrix(R).as_quat()
            kc,rc,_=conditioning(Jc)
            kt,rt,_=conditioning(Jt)
            error=1000*np.linalg.norm(c-target)
            margin=np.min(np.minimum(q-lo,hi-q))
            why=[]
            if error>a.tol_mm: why.append('center_residual')
            if rc<3 or kc>a.condition_limit: why.append('center_condition')
            if rt<3 or kt>a.condition_limit: why.append('tcp_condition')
            if margin<a.joint_margin_rad-1e-8: why.append('joint_margin')
            if np.any(abs(vel)>vmax+1e-8): why.append('joint_velocity')
            if i and np.max(np.abs(q-prev))>a.max_joint_step_rad+1e-8: why.append('joint_step')
            if not np.allclose(c,pt+R@offset,atol=1e-8):
                raise ValueError('Center/TCP FK geometry inconsistent')
            if why: bad.append((i,why))
            rows.append([time,*ps,*normal,*target,*c,*pt,*quat,*q,*vel,error,kc,kt,margin,int(not why),';'.join(why)])
            qc.append(q); qd.append(vel); errs.append(float(error)); condc.append(kc); condt.append(kt); margins.append(float(margin))
            prev=q
        cols=(['time_s']+[f'{prefix}_{axis}_m' for prefix in ['surface'] for axis in 'xyz']
            +[f'normal_{axis}' for axis in 'xyz']
            +[f'{prefix}_{axis}_m' for prefix in ['center_target','center_fk','tcp'] for axis in 'xyz']
            +[f'tcp_q{k}' for k in 'xyzw']+[f'q{i+1}_rad' for i in range(3)]
            +[f'qd{i+1}_rad_s' for i in range(3)]
            +['center_residual_mm','center_condition','tcp_condition','min_joint_margin_rad','pass','failure_reasons'])
        with (a.out/f'{label}.csv').open('w',newline='') as f:
            w=csv.writer(f); w.writerow(cols); w.writerows(rows)
        report=dict(samples=len(rows),failed_samples=len(bad),first_failure=bad[0] if bad else None,
                    max_center_residual_mm=max(errs),max_center_condition=max(condc) if np.isfinite(condc).all() else None,
                    max_tcp_condition=max(condt) if np.isfinite(condt).all() else None,min_joint_margin_rad=min(margins),
                    first_q_rad=qc[0].tolist(),last_q_rad=qc[-1].tolist(),
                    peak_joint_velocity_rad_s=np.max(np.abs(qd),axis=0).tolist(),
                    result='FAIL' if bad else 'PASS')
        return report, np.asarray(qc)

    a.out.mkdir(parents=True,exist_ok=True)
    # Hover stroke is a separate geometric preview experiment. The descent
    # starts at the SAME INITIAL hover state, never at the end of the hover stroke.
    summaries={}
    summaries['hover'], _=plan('hover',t,hover,p,n,first)
    td=np.linspace(0,a.descent_duration,max(2,int(np.ceil(a.descent_duration / np.median(np.diff(t))))+1))
    u=td/a.descent_duration
    scale=10*u**3-15*u**4+6*u**5
    ds=np.tile(p[0],(len(td),1))
    dn=np.tile(n[0],(len(td),1))
    descend=ds+(radius+a.clearance*(1-scale))[:,None]*dn
    summaries['descent'], qdesc=plan('descent',td,descend,ds,dn,first)
    summaries['contact'], _=plan('contact',t,contact,p,n,qdesc[-1])
    good=all(x['result']=='PASS' for x in summaries.values())
    files=[a.urdf,a.path,a.path.with_name('geometry.json'),a.data_dir/'gst0.yaml',a.data_dir/'xi_ai_anat.yaml']
    if exported: files.append(a.data_dir/'active_joint_names.yaml')
    meta=dict(result='PASS' if good else 'FAIL',dof=3,tool_link=a.tool_link,tip_link=a.tip_link,marker_link=a.marker_link,
              sphere_radius_m=radius,sphere_center_offset_in_tcp_m=offset.tolist(),hover_clearance_m=a.clearance,
              joint_names=tcp.names,joint_names_source='YAML, verified against URDF' if exported else 'URDF, numerically checked against ordered YAML screws',
              joint_lower_rad=lo.tolist(),joint_upper_rad=hi.tolist(),urdf_model_check=model_check,
              input_sha256={str(x.resolve()):hashlib.sha256(x.read_bytes()).hexdigest() for x in files},
              condition_limit=a.condition_limit,required_joint_margin_rad=a.joint_margin_rad,
              stages=summaries,warning='Offline sampled IK only. Assumes fixed synthesis base equals world and SDF agrees with geometry.json. No home-to-hover approach, other-link collision, self-collision, controller tracking, contact force or dynamics validation. Geometric contact is zero penetration, not a force command. Do not execute CSV directly.')
    (a.out/'contact_plan.json').write_text(json.dumps(meta,indent=2,allow_nan=False)+'\n')
    print(json.dumps(meta,indent=2,allow_nan=False))
    if a.plot:
        import matplotlib.pyplot as plt
        fig=plt.figure(figsize=(10,8))
        ax=fig.add_subplot(211,projection='3d')
        ax.plot(*p.T,label='Surface stroke')
        ax.plot(*contact.T,label='Contact sphere center')
        ax.plot(*hover.T,label='Hover sphere center')
        for label in ('hover','contact'):
            data=np.genfromtxt(a.out/f'{label}.csv',names=True,delimiter=',')
            xyz=np.column_stack([data[f'tcp_{k}_m'] for k in 'xyz'])
            ax.plot(*xyz.T,'--',label=f'{label} analytical TCP')
        ax.set(xlabel='World X [m]',ylabel='World Y [m]',zlabel='World Z [m]')
        ax.set_box_aspect(np.maximum(np.ptp(np.vstack((p,hover)),axis=0),.02))
        ax.legend(fontsize=8)
        ax2=fig.add_subplot(212)
        for label in ('hover','contact'):
            data=np.genfromtxt(a.out/f'{label}.csv',names=True,delimiter=',')
            ax2.plot(data['time_s'],data['tcp_condition'],label=f'{label} TCP')
            ax2.plot(data['time_s'],data['center_condition'],'--',label=f'{label} sphere center')
        ax2.axhline(a.condition_limit,color='r',ls=':',label='Guard')
        ax2.set(xlabel='Stroke time [s]',ylabel='Jacobian condition number')
        ax2.grid(); ax2.legend()
        fig.tight_layout(); fig.savefig(a.out/'contact_plan.png',dpi=180); plt.close(fig)
    return 0 if good else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, TypeError, ET.ParseError) as exc:
        sys.exit(f'ERROR: {exc}')
