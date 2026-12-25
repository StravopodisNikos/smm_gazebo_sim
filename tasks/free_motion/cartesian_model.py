"""Independent sampled URDF FK and conservative primitive separation checks.
Adapted from the SMM project's M04 geometric checker; no massage dependencies.
Only 3-R SMM with explicit primitive collisions and static ground plane.
Same rigid groups and the intended base mount/base-plane interfaces excluded.
A sampled PASS is not a continuous swept-volume or dynamic safety certificate.
"""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import minimize, lsq_linear
from scipy.spatial.transform import Rotation


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def vec(text, size=3):
    out = np.asarray(text.split(), float)
    if out.shape != (size,) or not np.isfinite(out).all():
        raise ValueError(f'Expected {size} finite numbers: {text}')
    return out


def origin(node):
    o = node.find('origin')
    T = np.eye(4)
    if o is not None:
        T[:3,3] = vec(o.get('xyz','0 0 0'))
        T[:3,:3] = Rotation.from_euler('xyz',vec(o.get('rpy','0 0 0'))).as_matrix()
    return T


@dataclass
class Shape:
    name: str
    link: str
    kind: int                         # box=0; sphere/ellipsoid=1; cylinder=2
    dims: np.ndarray                  # box half sides; ellipsoid radii; cylinder r,r,h/2
    T: np.ndarray
    group: int                        # fixed-connected rigid group; environment=-1


def shape(g):
    if g is None or len(g) != 1:
        raise ValueError('Expected exactly one collision geometry')
    c = g[0]
    def scalar(key):
        return float(c.get(key) or c.findtext(key))
    if c.tag == 'box':
        k,d = 0,vec(c.get('size') or c.findtext('size'))/2
    elif c.tag == 'sphere':
        k,d = 1,np.full(3,scalar('radius'))
    elif c.tag == 'ellipsoid':
        k,d = 1,vec(c.findtext('radii'))
    elif c.tag == 'cylinder':
        k,d = 2,np.array([scalar('radius'),scalar('radius'),scalar('length')/2])
    else:
        raise ValueError(f'Unsupported collision geometry: {c.tag}. Do not ignore it.')
    if not np.isfinite(d).all() or np.any(d<=0):
        raise ValueError('Invalid collision dimensions')
    return k,d


class Robot:
    def __init__(self,path,names):
        root=ET.parse(path).getroot()
        if root.tag!='robot' or len(names)!=3 or len(set(names))!=3:
            raise ValueError('Expected an expanded URDF and three unique active joints')
        links={l.get('name'):l for l in root.findall('link')}
        js=root.findall('joint')
        children={j.find('child').get('link') for j in js}
        if len(children)!=len(js) or set(links)-children!={'world'}:
            raise ValueError('Expected one URDF tree with root world')
        self.names=list(names)
        self.lo=np.zeros(3);self.hi=np.zeros(3);self.vmax=np.zeros(3)
        done={'world'};groups={'world':0};pending=js[:];self.joints=[]
        seen=set();next_group=1
        while pending:
            before=len(pending)
            for j in pending[:]:
                p,c=j.find('parent').get('link'),j.find('child').get('link')
                if p not in done:continue
                if c in done or c not in links:raise ValueError('Invalid joint tree')
                typ=j.get('type');axis=None;idx=-1
                if typ=='revolute':
                    idx=self.names.index(j.get('name'))
                    if idx in seen or j.find('mimic') is not None:raise ValueError('Unsupported joint')
                    seen.add(idx);axis=vec(j.find('axis').get('xyz'))
                    if np.linalg.norm(axis)<1e-12:raise ValueError('Zero rotation axis')
                    axis/=np.linalg.norm(axis)
                    lim=j.find('limit')
                    self.lo[idx],self.hi[idx],self.vmax[idx]=[float(lim.get(x)) for x in ('lower','upper','velocity')]
                    groups[c]=next_group;next_group+=1
                elif typ=='fixed':groups[c]=groups[p]
                else:raise ValueError(f'Unsupported joint type {typ}')
                self.joints.append((p,c,origin(j),axis,idx))
                done.add(c);pending.remove(j)
            if len(pending)==before:raise ValueError('Disconnected URDF tree')
        if len(seen)!=3 or done!=set(links) or not np.isfinite(np.r_[self.lo,self.hi,self.vmax]).all() or np.any(self.lo>=self.hi) or np.any(self.vmax<=0):
            raise ValueError('Invalid active joint set or limits')
        self.shapes=[]
        for name,l in links.items():
            for i,col in enumerate(l.findall('collision')):
                k,d=shape(col.find('geometry'))
                self.shapes.append(Shape(f'{name}:{i}',name,k,d,origin(col),groups[name]))
        parents={j.find('child').get('link'):j for j in js}
        chain=set(); link='tcp'
        while link in parents:
            j=parents[link]; chain.add(j.get('name'));link=j.find('parent').get('link')
        if not set(names) <= chain:raise ValueError('All active joints must be on TCP chain')
        if 'tcp' not in links or not self.shapes:
            raise ValueError('Missing TCP or robot collision geometry')
        self.effort = np.array([float(next(j for j in js if j.get('name') == name).find('limit').get('effort')) for name in names])
        if not np.isfinite(self.effort).all() or np.any(self.effort <= 0):
            raise ValueError('Invalid URDF effort ratings')

    def fk(self,q):
        W={'world':np.eye(4)}; axes=np.zeros((3,3));points=np.zeros((3,3))
        for p,c,T,axis,i in self.joints:
            F=W[p]@T
            if axis is not None:
                axes[i]=F[:3,:3]@axis
                points[i]=F[:3,3]
                F[:3,:3]=F[:3,:3]@Rotation.from_rotvec(axis*q[i]).as_matrix()
            W[c]=F
        tcp=W['tcp'][:3,3]
        Jt=np.cross(axes,tcp-points).T
        return W,tcp,Jt


def pose(node):
    p = node.find('pose')
    T = np.eye(4)
    if p is not None:
        if p.get('relative_to') or p.get('rotation_format','euler_rpy') != 'euler_rpy' or p.get('degrees','false') != 'false':
            raise ValueError('Unsupported SDF pose conventions')
        x = vec(p.text, 6)
        T[:3,3] = x[:3]
        T[:3,:3] = Rotation.from_euler('xyz', x[3:]).as_matrix()
    return T


def read_world(path):
    """Only explicit static ground plane in a free-space benchmark.
    Refuse anything else rather than assuming unknown objects are clear.
    """
    root = ET.parse(path).getroot()
    worlds = root.findall('world')
    if len(worlds) != 1:
        raise ValueError('Expected exactly one SDF world')
    w = worlds[0]
    if w.findall('include') or w.findall('actor') or w.findall('frame'):
        raise ValueError('Unsupported includes/actors/frames in free-space SDF')
    planes = []
    for m in w.findall('model'):
        if (m.get('name') != 'ground_plane' or
            m.findtext('static','false').strip().lower() not in ('true','1') or
            any(m.findall(tag) for tag in ('include','model','joint','frame','plugin'))):
            raise ValueError('Not an empty, static ground-plane world')
        for l in m.findall('link'):
            for i, col in enumerate(l.findall('collision')):
                g = col.find('geometry')
                if g is None or len(g) != 1 or g.find('plane') is None:
                    raise ValueError('Unexpected world collision geometry')
                T = pose(m) @ pose(l) @ pose(col)
                n = vec(g.findtext('plane/normal'))
                if np.linalg.norm(n) < 1e-12:
                    raise ValueError('Invalid plane')
                n = T[:3,:3] @ (n / np.linalg.norm(n))
                if not np.allclose(n, [0,0,1], atol=1e-9):
                    raise ValueError('Expected horizontal upward ground plane')
                planes.append((f"ground_plane::{l.get('name')}:{i}", T[:3,3], n))
    if len(planes) != 1:
        raise ValueError('Expected one explicit ground collision plane')
    return [], planes

def support(kind,d,local):
    """Support radius of an oriented centrally symmetric convex primitive."""
    box=np.sum(abs(local)*d[:,None,:],axis=-1)
    ell=np.linalg.norm(local*d[:,None,:],axis=-1)
    cyl=d[:,0,None]*np.linalg.norm(local[:,:,:2],axis=2)+d[:,2,None]*abs(local[:,:,2])
    return np.where(kind[:,None]==0,box,np.where(kind[:,None]==1,ell,cyl))


def h_single(k,d,v):
    if k==0:return float(abs(v)@d)
    if k==1:return float(np.linalg.norm(d*v))
    return float(d[0]*np.linalg.norm(v[:2])+d[2]*abs(v[2]))


def box_ellipsoid_witness(A,B,TA,TB):
    """Explicit point of intersection (not a signed penetration distance)."""
    if A.kind==1 and B.kind==0:
        A,B,TA,TB=B,A,TB,TA
    if A.kind!=0 or B.kind!=1:return None
    scale=np.diag(1/B.dims)@TB[:3,:3].T
    # Minimize ellipsoid level within the actual oriented box.
    M=scale@TA[:3,:3]; b=scale@(TA[:3,3]-TB[:3,3])
    sol=lsq_linear(M,-b,bounds=(-A.dims,A.dims),tol=1e-12)
    x=np.clip(sol.x,-A.dims,A.dims);level=float(np.linalg.norm(M@x+b)**2)
    if level<1-1e-7:
        return dict(point_world_m=(TA[:3,3]+TA[:3,:3]@x).tolist(),ellipsoid_level=level,
                    box=A.name,ellipsoid=B.name,interpretation='Point lies in box and strictly inside ellipsoid')
    return None


class Screen:
    """A positive projection gap is a certified lower bound on separation.
    Lack of a separating direction means FAIL/UNRESOLVED, not necessarily
    physical penetration; the explicit witness identifies confirmed overlap.
    """
    def __init__(self,robot,scene,planes,world_margin,self_margin):
        self.r=robot;self.shapes=robot.shapes+scene;self.planes=planes;nr=len(robot.shapes)
        self.pairs=[];self.excluded=[];self.margin=[]
        
        for i in range(nr):
            for j in range(i+1,len(self.shapes)):
                A,B=self.shapes[i],self.shapes[j]
                if A.group==B.group:
                    self.excluded.append((A.name,B.name,'same rigid group'))
                    continue
                if {A.link,B.link}=={'base_plate','base_link'}:
                    self.excluded.append((A.name,B.name,'intentional mechanical mounting interface'))
                    continue
                self.pairs.append((i,j))
                self.margin.append(world_margin if B.group<0 else self_margin)
        self.a,self.b=np.array(self.pairs).T
        self.margin=np.asarray(self.margin)
        self.world=np.array([self.shapes[j].group<0 for _,j in self.pairs])
        self.dims=np.array([s.dims for s in self.shapes]);self.kind=np.array([s.kind for s in self.shapes])
        self.world_margin=world_margin

    def evaluate(self,W):
        T=np.array([W[s.link]@s.T if s.group>=0 else s.T for s in self.shapes])
        a,b=self.a,self.b
        c=T[b,:3,3]-T[a,:3,3];R1=T[a,:3,:3];R2=T[b,:3,:3]
        A=R1.transpose(0,2,1);B=R2.transpose(0,2,1)
        crosses=np.cross(A[:,:,None,:],B[:,None,:,:]).reshape(len(a),9,3)
        m1=np.einsum('pi,pij->pj',np.einsum('pi,pij->pj',c,R1)/self.dims[a]**2,A)
        m2=np.einsum('pi,pij->pj',np.einsum('pi,pij->pj',c,R2)/self.dims[b]**2,B)
        V=np.concatenate([c[:,None,:],A,B,crosses,m1[:,None,:],m2[:,None,:]],axis=1)
        norms=np.linalg.norm(V,axis=-1);V/=np.maximum(norms[:,:,None],1e-14)
        dots=np.einsum('pki,pi->pk',V,c)
        gaps=abs(dots)-support(self.kind[a],self.dims[a],V@R1)-support(self.kind[b],self.dims[b],V@R2)
        gaps[norms<1e-12]=-np.inf
        gap=np.max(gaps,axis=1);use=np.ones(len(a),bool)
        fails=[]
        for idx in np.flatnonzero(use&(gap<self.margin)):
            i,j=a[idx],b[idx];k1,k2=self.kind[i],self.kind[j];d1,d2=self.dims[i],self.dims[j]
            # Find a better separating direction. Even if the optimizer fails,
            # only an independently re-evaluated positive gap can certify PASS.
            def f(n):
                norm=np.linalg.norm(n)
                if norm<1e-12:return -1e6
                n=n/norm
                return float(n@c[idx]-h_single(k1,d1,n@R1[idx])-h_single(k2,d2,n@R2[idx]))
            candidate=int(gaps[idx].argmax());start=V[idx,candidate]*np.sign(dots[idx,candidate] or 1)
            w=box_ellipsoid_witness(self.shapes[i],self.shapes[j],T[i],T[j])
            if w is None:
                z=minimize(lambda n:-f(n),start,method='SLSQP',
                           constraints=[{'type':'eq','fun':lambda n:n@n-1}],
                           options={'ftol':1e-10,'maxiter':60})
                if np.isfinite(z.x).all():gap[idx]=max(gap[idx],f(z.x))
            if w is not None or gap[idx]<self.margin[idx]-1e-10:
                fails.append(dict(pair=[self.shapes[i].name,self.shapes[j].name],lower_bound_m=float(gap[idx]),
                                  required_m=float(self.margin[idx]),status='CONFIRMED_INTERSECTION' if w else 'SEPARATION_NOT_CERTIFIED',
                                  witness=w))
        plane_gap=[]
        for name,p,n in self.planes:
            for i,s in enumerate(self.r.shapes):
                if s.link=='base_plate' and name.startswith('ground_plane::'):continue
                d=float(n@(T[i,:3,3]-p)-h_single(s.kind,s.dims,n@T[i,:3,:3]))
                plane_gap.append(d)
                if d<self.world_margin-1e-10:
                    fails.append(dict(pair=[s.name,name],lower_bound_m=d,required_m=self.world_margin,status='GROUND_MARGIN_FAILED',witness=None))
        # Numerical projection lower bounds, never label as exact distances.
        world=float(min(np.min(gap[use&self.world], initial=np.inf),min(plane_gap,default=float('inf'))))
        selfclear=float(np.min(gap[use&~self.world]))
        return world,selfclear,fails

