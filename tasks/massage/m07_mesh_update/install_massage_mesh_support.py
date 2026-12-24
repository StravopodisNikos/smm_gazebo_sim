#!/usr/bin/env python3
"""Install narrowly scoped mesh support into existing M04/M06 scripts.

Checks every replacement anchor before making backups or writes. Does not
modify M07, the robot URDF, the synthesis files, controllers, or world files.
"""
import argparse
from datetime import datetime
from pathlib import Path
import shutil


def replace_once(src,old,new,name):
    if src.count(old)!=1:
        raise ValueError(f'{name}: expected one matching code block; no files changed. Send this script for review.')
    return src.replace(old,new,1)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--task-dir',type=Path,required=True);a=ap.parse_args()
    root=a.task_dir.resolve(); helper=Path(__file__).with_name('massage_ellipsoid_mesh.py'); dest=root/helper.name
    if dest.exists():raise ValueError(f'{dest} already exists; stop to avoid overwriting')
    patches={
      'massage_surface_path.py':[
        ('import numpy as np\n','import numpy as np\nfrom massage_ellipsoid_mesh import surface_radii\n'),
        ('''    radii = collision.findtext('geometry/ellipsoid/radii')
    if radii is None:
        raise ValueError('Surface collision is not an ellipsoid. Correct the SDF first.')
    a = np.array([float(v) for v in radii.split()])
    if a.shape != (3,) or not np.all(np.isfinite(a)) or np.any(a <= 0):
        raise ValueError('Invalid ellipsoid radii')
''','''    a, _mesh_certificate = surface_radii(sdf, link, collision)
''')],
      'massage_approach_plan.py':[
        ('from massage_surface_path import pose, geometry as surface_geometry\n', 'from massage_surface_path import pose, geometry as surface_geometry\nfrom massage_ellipsoid_mesh import mesh_input_paths\n'),
        ('''                else:
                    k,d=shape(g);shapes.append(Shape(name,name,k,d,T,-1))
''','''                elif g is not None and g.find('mesh') is not None:
                    if (m.get('name'),l.get('name')) != ('human_back_target','back_surface'):
                        raise ValueError('Only the certified massage ellipsoid mesh is supported')
                    # The verified mesh lies wholly inside the nominal ellipsoid.
                    # Screen all unintended collisions against that conservative
                    # larger envelope, while retaining the same tool contact pair.
                    d, T_nominal = surface_geometry(path,m.get('name'),l.get('name'))
                    if not np.allclose(T,T_nominal,atol=1e-10,rtol=0):
                        raise ValueError('Mesh/envelope pose disagreement')
                    shapes.append(Shape(name,name,1,d,T,-1))
                else:
                    k,d=shape(g);shapes.append(Shape(name,name,k,d,T,-1))
'''),
        ("[a.urdf,a.sdf,a.geometry,a.contact_plan,a.hover]+([a.descent,a.contact] if a.contact else [])}","[a.urdf,a.sdf,a.geometry,a.contact_plan,a.hover]+([a.descent,a.contact] if a.contact else [])+mesh_input_paths(a.sdf)}")],
      'massage_trajectory_executor_v2.py':[
        ('from massage_approach_plan import Robot, Screen, read_world, digest, rows_csv\n','from massage_approach_plan import Robot, Screen, read_world, digest, rows_csv\nfrom massage_ellipsoid_mesh import mesh_input_paths\n'),
        ('    require_digest(report, a.sdf)\n','''    require_digest(report, a.sdf)
    for mesh_path in mesh_input_paths(a.sdf):
        require(report['input_sha256'].get(str(mesh_path)) == digest(mesh_path),
                f'Collision mesh missing from screened input fingerprints: {mesh_path}')
''')]
    }
    planned={}
    for name,replacements in patches.items():
        p=root/name;src=p.read_text()
        for old,new in replacements:src=replace_once(src,old,new,name)
        compile(src,str(p),'exec');planned[p]=src
    compile(helper.read_text(),str(helper),'exec')
    backup=root/('backup_before_ellipsoid_mesh_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));backup.mkdir()
    for p in planned:shutil.copy2(p,backup/p.name)
    for p,src in planned.items():p.write_text(src)
    shutil.copy2(helper,dest)
    print(f'Installed mesh support. Original scripts backed up in {backup}')

if __name__=='__main__':main()
