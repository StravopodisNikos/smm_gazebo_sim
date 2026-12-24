#!/usr/bin/env python3
"""Generate a separate non-rigid Gazebo world from the screened massage world."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def require(ok, text):
    if not ok:
        raise ValueError(text)


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def vector(s, n):
    v = np.array([float(i) for i in s.split()])
    require(v.shape == (n,) and np.isfinite(v).all(), "Invalid vector")
    return v


def pose(e):
    p = e.find('pose')
    T = np.eye(4)
    if p is not None:
        require(not p.attrib, 'Only plain XYZ/RPY poses are supported')
        a = vector(p.text, 6)
        T[:3, :3] = Rotation.from_euler('xyz', a[3:]).as_matrix()
        T[:3, 3] = a[:3]
    return T


def fmt(v):
    return ' '.join(format(float(x), '.17g') for x in v)


def pose_text(T):
    return fmt(np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_euler('xyz')])


def generate(a):
    src, dst, urdf, plugin = [p.resolve() for p in (a.sdf, a.out_sdf, a.urdf, a.plugin)]
    out = dst.with_suffix('.manifest.json')
    require(src.parent == dst.parent, 'Keep generated world in same directory as original')
    require(src != dst and not dst.exists() and not out.exists(), 'Choose a new runtime world and manifest')
    require(plugin.is_file(), 'Compile the Gazebo plugin first')
    # Only the existing screened scene is supported.
    from massage_approach_plan import read_world
    scene, _ = read_world(src)
    shape = [s for s in scene if s.name.startswith('human_back_target::back_surface:')]
    require(len(shape) == 1 and shape[0].kind == 1, 'Expected one screened ellipsoid')
    root = ET.parse(src).getroot()
    w = root.find('world')
    require(w.get('name') == 'smm_world', 'Expected smm_world')
    m = w.find("model[@name='human_back_target']")
    require(m is not None and m.findtext('static', '').strip().lower() in ('true','1'),
            'Expected static human_back_target')
    l = m.find("link[@name='back_surface']")
    require(l is not None and len(m.findall('link')) == 1, 'Expected single back_surface link')
    vis = l.findall('visual')
    require(len(vis) == 1 and vis[0].find('geometry/ellipsoid') is not None,
            'Expected one ellipsoid visual')
    radii = vector(vis[0].findtext('geometry/ellipsoid/radii'), 3)
    T = pose(m) @ pose(l) @ pose(vis[0])
    require(np.allclose(T,shape[0].T,atol=1e-10,rtol=0) and
            np.allclose(radii,shape[0].dims,atol=1e-10,rtol=0), 'Planning and visual geometry disagree')
    for el in l.findall('collision') + l.findall('sensor'):
        l.remove(el)
    # Remove target-specific contact/touch systems; leave all other systems untouched.
    removed = []
    for el in m.findall('plugin') + l.findall('plugin'):
        name = el.get('name','') + ' ' + el.get('filename','')
        require('touch' in name.lower() or 'contact' in name.lower(),
                'Unexpected target plugin: review before removing collision')
        (m if el in list(m) else l).remove(el)
        removed.append(name)
    u = ET.parse(urdf).getroot()
    tool = u.find("link[@name='massage_tool']")
    require(tool is not None and len(tool.findall('collision')) == 1, 'Expected one tool sphere')
    col = tool.find('collision')
    sphere = col.find('geometry/sphere')
    require(sphere is not None, 'Expected spherical tool collision')
    radius = float(sphere.get('radius'))
    origin = col.find('origin')
    center = vector(origin.get('xyz','0 0 0') if origin is not None else '0 0 0',3)
    require(np.isfinite(radius) and radius > 0, 'Invalid sphere radius')
    require(np.isfinite([a.stiffness,a.damping,a.friction]).all() and
            2000 <= a.stiffness <= 10000 and 0 <= a.damping <= 100 and 0 <= a.friction <= .6,
            'Experimental range: stiffness 2000..10000, damping 0..100, friction 0..0.6')
    # 1 ms physics, matching the existing 1000 Hz controller; do not change detector.
    phys = w.findall('physics')
    require(len(phys)<=1,'Multiple physics blocks are unsupported')
    phy = phys[0] if phys else ET.SubElement(w,'physics',{'name':'massage_physics','type':'dart'})
    step = phy.find('max_step_size')
    if step is None: step = ET.SubElement(phy,'max_step_size')
    previous_step = step.text
    step.text = '0.001'
    rtf = phy.find('real_time_factor')
    if rtf is None: rtf = ET.SubElement(phy,'real_time_factor')
    rtf.text = '1.0'
    require(not any('smm_compliant_contact' in e.get('filename','') for e in w.findall('plugin')), 'Plugin already present')
    params = dict(radii=fmt(radii), sphere_center=fmt(center), sphere_radius=radius,
                  surface_pose=pose_text(pose(vis[0])), expected_world_surface_pose=pose_text(T),
                  stiffness=a.stiffness,damping=a.damping,friction=a.friction,
                  friction_velocity=.002,damping_onset=.0002,max_depth=.003,max_force=20.)
    manifest=dict(schema=1, planning_sdf=str(src), planning_sdf_sha256=digest(src),
                  runtime_sdf=str(dst), urdf=str(urdf), urdf_sha256=digest(urdf),
                  plugin=str(plugin), plugin_sha256=digest(plugin),
                  params=params, physics_dt_s=.001, previous_physics_step=previous_step,
                  removed_target_plugins=removed)
    manifest['config_id']=hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()
    system=ET.SubElement(w,'plugin',{'filename':str(plugin),'name':'smm::CompliantContact'})
    for key,value in dict(config_id=manifest['config_id'],**params).items():
        ET.SubElement(system,key).text=str(value)
    ET.indent(root,space='  ')
    ET.ElementTree(root).write(dst,encoding='utf-8',xml_declaration=True)
    manifest['runtime_sdf_sha256']=digest(dst)
    out.write_text(json.dumps(manifest,indent=2)+'\n')
    print(f'Created runtime world: {dst}\nManifest: {out}\nConfiguration ID: {manifest["config_id"]}')
    print('No rigid phantom collision remains; all other scene geometry retained.')


def verify_manifest(path, sdf, urdf):
    m = json.loads(Path(path).read_text())
    require(m.get('schema') == 1, 'Unsupported manifest schema')
    expected = m['config_id']
    require(re.fullmatch('[0-9a-f]{64}',expected) is not None,'Bad configuration ID')
    check=dict(m)
    del check['config_id']
    del check['runtime_sdf_sha256']
    require(hashlib.sha256(json.dumps(check,sort_keys=True).encode()).hexdigest()==expected,'Manifest configuration modified')
    for p,key in [(sdf,'planning_sdf_sha256'),(urdf,'urdf_sha256'),
                  (m['runtime_sdf'],'runtime_sdf_sha256'),(m['plugin'],'plugin_sha256')]:
        require(digest(p)==m[key],f'Changed compliant input: {p}')
    root=ET.parse(m['runtime_sdf']).getroot()
    w=root.find('world')
    l=w.find("model[@name='human_back_target']/link[@name='back_surface']")
    require(l is not None and not l.findall('collision') and not l.findall('sensor'),'Runtime phantom still has collision or contact sensor')
    plugins=[e for e in w.findall('plugin') if e.get('name')=='smm::CompliantContact']
    require(len(plugins)==1 and plugins[0].findtext('config_id')==expected and
            plugins[0].get('filename')==m['plugin'],'Runtime system/config mismatch')
    return m


def live_check(m):
    # Status is emitted only after the actual model and point velocities are verified.
    # Run without publishing any commands. The CLI outputs protobuf text.
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        try:
            result=subprocess.run(['gz','topic','-e','-t','/massage/compliant_status'],
                                  capture_output=True,timeout=2)
            raw=result.stdout
        except subprocess.TimeoutExpired as e:
            raw=e.stdout or b''
        lines=raw.decode(errors='replace')
        if ' FAULT ' in lines:
            raise RuntimeError('Compliant world plugin reports FAULT: '+lines[-500:])
        ids=re.findall(r'data:\s*"([0-9a-f]{64}) READY"',lines)
        if ids:
            require(set(ids)=={m['config_id']},'Wrong compliant world or multiple publishers')
            print('LIVE COMPLIANT WORLD PASS: expected configuration READY',flush=True)
            return
    raise RuntimeError('No verified compliant world heartbeat. Launch generated SDF unpaused; check Gazebo plugin log.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sdf',type=Path,required=True)
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--plugin',type=Path,required=True)
    p.add_argument('--out-sdf',type=Path,required=True)
    p.add_argument('--stiffness',type=float,default=5000.)
    p.add_argument('--damping',type=float,default=30.)
    p.add_argument('--friction',type=float,default=.3)
    generate(p.parse_args())


if __name__=='__main__':
    main()
