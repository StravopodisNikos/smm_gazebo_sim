#!/usr/bin/env python3
"""Offline geometry planner for the SMM ellipsoidal massage surface.
No ROS publishers; no robot commands. Coordinates x0/y are ellipsoid-local metres.
Requires numpy; matplotlib only with --plot or --show.
Supports the present SDF's ordinary nested poses (no relative_to / degrees / quaternion poses).
"""
import argparse
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from massage_ellipsoid_mesh import surface_radii


def pose(node):
    p = node.find('pose')
    T = np.eye(4)
    if p is None:
        return T
    if p.attrib:
        raise ValueError(f'Unsupported pose attributes: {p.attrib}')
    x, y, z, r, pitch, yaw = map(float, p.text.split())
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    T[:3, 3] = [x, y, z]
    return T


def geometry(sdf, model_name, link_name):
    root = ET.parse(sdf).getroot()
    model = root.find(f'./world/model[@name="{model_name}"]')
    if model is None:
        raise ValueError(f'Model {model_name} not found')
    if model.findtext('static', '').strip().lower() not in ('true', '1'):
        raise ValueError('This offline planner requires a static surface')
    link = model.find(f'./link[@name="{link_name}"]')
    if link is None:
        raise ValueError(f'Link {link_name} not found')
    shapes = link.findall('collision')
    if len(shapes) != 1:
        raise ValueError('Expected exactly one surface collision')
    collision = shapes[0]
    a, _mesh_certificate = surface_radii(sdf, link, collision)
    T = pose(model) @ pose(link) @ pose(collision)
    visual = link.find('visual')
    if visual is not None:
        rv = visual.findtext('geometry/ellipsoid/radii')
        if rv is None or not np.allclose(a, list(map(float, rv.split()))) or not np.allclose(T, pose(model) @ pose(link) @ pose(visual)):
            raise ValueError('Visual/collision ellipsoid mismatch')
    return a, T


def generate(radii, T, x0, y0, stroke, duration, hz, normal_force, clearance, y_end=None):
    a, b, c = radii
    t = np.linspace(0, duration, int(np.ceil(duration * hz)) + 1)
    u = t / duration
    s = 10*u**3 - 15*u**4 + 6*u**5
    sd = (30*u**2 - 60*u**3 + 30*u**4) / duration
    x = x0 - stroke*s
    dy = 0.0 if y_end is None else y_end-y0
    y = y0 + dy*s
    h = 1 - (x/a)**2 - (y/b)**2
    if np.min(h) <= 0.05:
        raise ValueError('Path leaves upper patch or approaches the ellipsoid rim (h <= 0.05)')
    z = c*np.sqrt(h)
    local = np.column_stack((x, y, z))
    n = local / radii**2
    n /= np.linalg.norm(n, axis=1)[:, None]
    xd = -stroke*sd
    yd = dy*sd
    zd = -(c*c/z)*(x*xd/(a*a)+y*yd/(b*b))
    v = np.column_stack((xd, yd, zd))
    R = T[:3, :3]
    p = local @ R.T + T[:3, 3]
    n = n @ R.T
    v = v @ R.T
    # Geometric clearance point only, NOT a compensated robot TCP command.
    hover = p + clearance*n
    reaction = normal_force*n  # environment-on-robot desired convention
    assert np.allclose(np.sum((local/radii)**2, axis=1), 1.)
    assert np.allclose(np.linalg.norm(n, axis=1), 1.)
    assert np.allclose(np.sum(v*n, axis=1), 0., atol=1e-10)
    return t, p, n, v, hover, reaction


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sdf', required=True, type=Path)
    ap.add_argument('--model', default='human_back_target')
    ap.add_argument('--link', default='back_surface')
    ap.add_argument('--x0', type=float, default=-0.12, help='Local starting x [m]')
    ap.add_argument('--y', type=float, default=0.10, help='Local y [m]')
    ap.add_argument('--y-end', type=float, default=None, help='Optional final local y [m]; default holds y fixed')
    ap.add_argument('--stroke', type=float, default=0.10, help='Negative local x travel [m], not arc length')
    ap.add_argument('--duration', type=float, default=10., help='Stroke simulation time [s]')
    ap.add_argument('--hz', type=float, default=100.)
    ap.add_argument('--normal-force', type=float, default=5.)
    ap.add_argument('--clearance', type=float, default=0.02, help='Geometric surface normal offset [m]')
    ap.add_argument('--out', type=Path, default=Path('results/geometry'))
    ap.add_argument('--plot', action='store_true')
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args()
    for key in ('stroke', 'duration', 'hz', 'normal_force', 'clearance'):
        if not np.isfinite(getattr(a,key)) or getattr(a,key) <= 0:
            ap.error(f'--{key} must be finite and positive')
    if not np.isfinite([a.x0,a.y,a.y if a.y_end is None else a.y_end]).all():
        ap.error('Invalid starting coordinates')
    if a.duration*a.hz > 1e6:
        ap.error('Too many samples')
    radii, T = geometry(a.sdf, a.model, a.link)
    t, p, n, v, hover, f = generate(radii, T, a.x0, a.y, a.stroke, a.duration, a.hz, a.normal_force, a.clearance, a.y_end)
    a.out.mkdir(parents=True, exist_ok=True)
    columns = ['time_s'] + [f'{prefix}_{axis}{suffix}' for prefix,suffix in [('surface','_m'),('normal',''),('surface_velocity','_m_s'),('hover','_m'),('desired_reaction','_N')] for axis in 'xyz']
    with (a.out/'surface_path.csv').open('w',newline='') as fp:
        w = csv.writer(fp); w.writerow(columns); w.writerows(np.column_stack((t,p,n,v,hover,f)))
    meta = dict(sdf=str(a.sdf), radii_m=radii.tolist(), world_from_ellipsoid=T.tolist(), local_x_travel_m=a.stroke, local_y_travel_m=(0.0 if a.y_end is None else a.y_end-a.y), projected_stroke_length_m=float(np.hypot(a.stroke,0.0 if a.y_end is None else a.y_end-a.y)), duration_s=a.duration, normal_force_N=a.normal_force, clearance_m=a.clearance, surface_start_m=p[0].tolist(), surface_end_m=p[-1].tolist(), surface_arc_length_m=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()), maximum_surface_speed_m_s=float(np.linalg.norm(v,axis=1).max()), samples=len(t), force_convention='environment on robot, outward normal', warning='Geometry only: no IK, collision screening, or TCP contact offset compensation. Do not execute as robot references.')
    (a.out/'geometry.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(json.dumps(meta,indent=2))
    if a.plot or a.show:
        import matplotlib.pyplot as plt
        u, vv = np.meshgrid(np.linspace(0,2*np.pi,100),np.linspace(0,np.pi/2,40))
        P = np.stack((radii[0]*np.cos(u)*np.sin(vv),radii[1]*np.sin(u)*np.sin(vv),radii[2]*np.cos(vv)),axis=-1) @ T[:3,:3].T + T[:3,3]
        fig = plt.figure(figsize=(9,7)); ax=fig.add_subplot(111,projection='3d')
        ax.plot_surface(P[:,:,0],P[:,:,1],P[:,:,2],alpha=.2,linewidth=0)
        ax.plot(*p.T,label='Surface stroke',linewidth=2)
        ax.plot(*hover.T,label='Geometric clearance',linestyle='--')
        idx=np.linspace(0,len(p)-1,7,dtype=int)
        ax.quiver(*p[idx].T,*n[idx].T,length=.035,normalize=True,label='Outward normal')
        ax.set(xlabel='World X [m]',ylabel='World Y [m]',zlabel='World Z [m]',title='SMM massage — geometric path only')
        xyz=np.vstack((P.reshape(-1,3),hover,p[idx]+.035*n[idx])); ax.set_box_aspect(np.ptp(xyz,axis=0)); ax.legend(); fig.tight_layout(); fig.savefig(a.out/'surface_path.png',dpi=180)
        if a.show: plt.show()
        plt.close(fig)

if __name__ == '__main__':
    main()
