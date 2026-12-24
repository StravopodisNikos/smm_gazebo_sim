#!/usr/bin/env python3
"""Generate and certify an inscribed ellipsoidal STL for the SMM Gazebo world.

The visual ellipsoid defines the exact analytical envelope. Mesh vertices and
its convex hull are verified in normalized ellipsoid coordinates. No robot
commands, no ROS, no changes to the source SDF or the controller.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull

MAX_ERROR_M = 0.0001
# Binary STL: 50 bytes per triangle, no platform-dependent alignment.
STL = np.dtype([('normal', '<f4', (3,)), ('xyz', '<f4', (3, 3)), ('attr', '<u2')])


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def radii_from_text(text):
    a = np.asarray([float(x) for x in (text or '').split()], dtype=float)
    require(a.shape == (3,) and np.isfinite(a).all() and np.all(a > 0), 'Invalid ellipsoid radii')
    return a


def target(root):
    link = root.find('./world/model[@name="human_back_target"]/link[@name="back_surface"]')
    require(link is not None, 'Missing human_back_target/back_surface')
    collisions = link.findall('collision')
    require(len(collisions) == 1, 'Expected exactly one target collision')
    return link, collisions[0]


def visual_radii(link):
    visuals = link.findall('visual')
    require(len(visuals) == 1, 'Expected exactly one analytical ellipsoid visual')
    return radii_from_text(visuals[0].findtext('geometry/ellipsoid/radii'))


def mesh_path_from_collision(collision):
    geom = collision.find('geometry')
    require(geom is not None and len(geom) == 1 and geom[0].tag == 'mesh', 'Expected single mesh')
    m = geom[0]
    require(set(e.tag for e in m) <= {'uri', 'scale'}, 'Unsupported mesh options')
    scale = np.asarray([float(x) for x in m.findtext('scale', '1 1 1').split()])
    require(scale.shape == (3,) and np.array_equal(scale, np.ones(3)), 'Expected STL in metres, scale 1 1 1')
    uri = urlsplit(m.findtext('uri', ''))
    require(uri.scheme == 'file' and not uri.netloc and not uri.query and not uri.fragment,
            'Expected an absolute local file:// mesh URI')
    path = Path(unquote(uri.path))
    require(path.is_absolute() and path.is_file(), f'Missing absolute collision mesh: {path}')
    return path.resolve()


def verify_mesh(path, radii):
    """Prove this closed mesh bounds the origin and is contained by the nominal ellipsoid.

    In normalized coordinates the minimum hull plane distance d gives an inner
    ball of radius d. Scaling by the largest semiaxis gives an upper bound on
    Euclidean Hausdorff distance between nominal and mesh surfaces.
    Uses the actual float32 STL vertex bytes, not ideal generator coordinates.
    """
    path = Path(path).resolve()
    b = path.read_bytes()
    require(len(b) >= 84, 'Invalid binary STL')
    n = struct.unpack_from('<I', b, 80)[0]
    require(4 <= n <= 200000 and len(b) == 84 + 50*n, 'Invalid STL size / triangle count')
    a = np.frombuffer(b, dtype=STL, count=n, offset=84)
    xyz = a['xyz'].astype(float)
    normals = a['normal'].astype(float)
    require(np.isfinite(xyz).all() and np.isfinite(normals).all(), 'Nonfinite STL')
    vertices, iv = np.unique(xyz.reshape(-1, 3), axis=0, return_inverse=True)
    faces = iv.reshape(-1, 3)
    unit = vertices / radii
    max_norm = float(np.max(np.linalg.norm(unit, axis=1)))
    require(max_norm <= 1.0, 'Mesh protrudes beyond the analytic ellipsoid')
    hull = ConvexHull(unit)
    # All triangles must be exactly the convex hull boundary, without holes,
    # extra interior faces, duplicate faces or a missing patch.
    def canonical(f):
        s = np.sort(f, axis=1)
        return s[np.lexsort((s[:,2],s[:,1],s[:,0]))]
    require(len(hull.vertices) == len(vertices) and np.array_equal(canonical(faces), canonical(hull.simplices)),
            'STL is not exactly a closed convex hull surface')
    cross = np.cross(xyz[:,1]-xyz[:,0], xyz[:,2]-xyz[:,0])
    require(np.all(np.einsum('ij,ij->i', cross, xyz.mean(axis=1)) > 0), 'STL winding is not outward')
    require(np.all(np.einsum('ij,ij->i', cross, normals) > 0), 'Incorrect STL normals')
    d = float(np.min(-hull.equations[:,3]))
    require(d > 0., 'Origin is outside collision hull')
    error = float(np.max(radii)*(1-d))
    require(error <= MAX_ERROR_M, f'Collision mesh bound {error*1000:.6f} mm exceeds 0.1 mm')
    return dict(mesh=str(path), sha256=hashlib.sha256(b).hexdigest(), vertices=len(vertices),
                triangles=n, radii_m=np.asarray(radii).tolist(), max_normalized_vertex_radius=max_norm,
                inner_normalized_radius=d, max_surface_distance_bound_m=error,
                max_surface_distance_bound_mm=1000*error, outside_nominal=False)


def surface_radii(sdf, link, collision):
    """Return nominal radii and certificate for the one permitted mesh."""
    r = collision.findtext('geometry/ellipsoid/radii')
    if r is not None:
        return radii_from_text(r), None
    a = visual_radii(link)
    path = mesh_path_from_collision(collision)
    return a, verify_mesh(path, a)


def mesh_input_paths(sdf):
    link, collision = target(ET.parse(sdf).getroot())
    if collision.find('geometry/mesh') is None:
        return []
    return [mesh_path_from_collision(collision)]


def mesh_bytes(radii, subdivisions=5):
    # Unit icosahedron, recursively subdivided and projected onto the sphere.
    phi = (1 + np.sqrt(5.0))/2
    v = np.array([(0,s,t*phi) for s in (-1,1) for t in (-1,1)] +
                 [(s,t*phi,0) for s in (-1,1) for t in (-1,1)] +
                 [(t*phi,0,s) for s in (-1,1) for t in (-1,1)], float)
    v /= np.linalg.norm(v, axis=1)[:,None]
    vertices = [x for x in v]
    faces = ConvexHull(v).simplices.tolist()
    for _ in range(subdivisions):
        mids, refined = {}, []
        def mid(i,j):
            key=tuple(sorted((i,j)))
            if key not in mids:
                x=vertices[i]+vertices[j]
                mids[key]=len(vertices); vertices.append(x/np.linalg.norm(x))
            return mids[key]
        for i,j,k in faces:
            a,b,c=mid(i,j),mid(j,k),mid(k,i)
            refined.extend([(i,a,c),(a,j,b),(c,b,k),(a,b,c)])
        faces=refined
    # Shrink slightly before float32 conversion. The actual STL is certified
    # independently, so roundoff cannot silently invalidate containment.
    p = (np.asarray(vertices)*radii*(1-1e-6)).astype('<f4').astype(float)
    # Construct the exact hull after quantization rather than assuming the
    # ideal triangulation remains convex after rounding.
    faces = ConvexHull(p/radii).simplices.copy()
    t=p[faces]
    n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); flip=np.einsum('ij,ij->i',n,t.mean(axis=1))<0
    faces[flip]=faces[flip][:,[0,2,1]]
    t=p[faces];n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);n/=np.linalg.norm(n,axis=1)[:,None]
    out=np.zeros(len(t),dtype=STL);out['xyz']=t;out['normal']=n
    return b'SMM certified inscribed ellipsoid STL in metres'.ljust(80,b' ') + struct.pack('<I',len(t)) + out.tobytes()


def make(sdf, out_sdf, mesh):
    sdf, out_sdf, mesh = Path(sdf).resolve(), Path(out_sdf).resolve(), Path(mesh).resolve()
    require(sdf != out_sdf and not out_sdf.exists() and not mesh.exists(), 'Choose fresh output SDF and STL paths')
    require(mesh.suffix.lower() == '.stl', 'Expected .stl mesh filename')
    tree = ET.parse(sdf, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    link, collision = target(tree.getroot())
    r = radii_from_text(collision.findtext('geometry/ellipsoid/radii'))
    require(np.array_equal(r, visual_radii(link)), 'Original visual/collision radii differ')
    def local_pose(node):
        p=node.find('pose')
        require(p is None or not p.attrib, 'Unsupported relative pose')
        return np.asarray([float(x) for x in (p.text if p is not None else '0 0 0 0 0 0').split()])
    require(np.array_equal(local_pose(collision), local_pose(link.find('visual'))), 'Original visual/collision poses differ')
    mesh.parent.mkdir(parents=True,exist_ok=True); out_sdf.parent.mkdir(parents=True,exist_ok=True)
    mesh.write_bytes(mesh_bytes(r))
    certificate = verify_mesh(mesh,r)
    geom=collision.find('geometry'); old=geom.find('ellipsoid');geom.remove(old)
    m=ET.SubElement(geom,'mesh');ET.SubElement(m,'uri').text=mesh.as_uri();ET.SubElement(m,'scale').text='1 1 1'
    ET.indent(tree,space='  ');tree.write(out_sdf,encoding='utf-8',xml_declaration=True)
    cert_path=mesh.with_suffix('.json');cert_path.write_text(json.dumps(certificate,indent=2)+'\n')
    print(json.dumps(certificate,indent=2)); print(f'New world: {out_sdf}')
    return certificate


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sdf',required=True,type=Path);p.add_argument('--out-sdf',required=True,type=Path);p.add_argument('--mesh',required=True,type=Path)
    a=p.parse_args();make(a.sdf,a.out_sdf,a.mesh)


if __name__=='__main__':
    main()
