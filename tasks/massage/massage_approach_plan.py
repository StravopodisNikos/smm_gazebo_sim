#!/usr/bin/env python3
"""Offline M1 primitive collision and Jacobian-branch screening for the 3-DOF SMM.

Checks URDF FK independently of the screw planner. Supports only the actual
massage world's static nested poses and convex primitive collision geometries.
No ROS interfaces, no motion, no collision-disable commands. A PASS is a
sampled *separation-bound* check, not continuous/dynamic/contact certification.
Requires NumPy, SciPy, and existing massage_surface_path.py.
"""
import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import minimize, lsq_linear
from scipy.spatial.transform import Rotation
from massage_surface_path import pose, geometry as surface_geometry
from massage_ellipsoid_mesh import mesh_input_paths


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
        if 'tcp' not in links or 'massage_tool' not in links or 'tcp_contact_link' not in links:
            raise ValueError('Missing analytical TCP/tool/marker')
        tool=[s for s in self.shapes if s.link=='massage_tool']
        if len(tool)!=1 or tool[0].kind!=1 or not np.allclose(tool[0].dims,tool[0].dims[0]):
            raise ValueError('Expected exactly one spherical massage collision')
        if any(s.link=='tcp_contact_link' for s in self.shapes):raise ValueError('Red TCP marker still collides')
        self.tool=tool[0]
        self.radius=float(tool[0].dims[0])

    def fk(self,q):
        W={'world':np.eye(4)}; axes=np.zeros((3,3));points=np.zeros((3,3))
        for p,c,T,axis,i in self.joints:
            F=W[p]@T
            if axis is not None:
                axes[i]=F[:3,:3]@axis
                points[i]=F[:3,3]
                F[:3,:3]=F[:3,:3]@Rotation.from_rotvec(axis*q[i]).as_matrix()
            W[c]=F
        tcp=W['tcp'][:3,3];c=(W[self.tool.link]@self.tool.T)[:3,3]
        Jt=np.cross(axes,tcp-points).T; Jc=np.cross(axes,c-points).T
        return W,tcp,c,Jt,Jc


def read_world(path):
    root=ET.parse(path).getroot()
    worlds=root.findall('world')
    if len(worlds)!=1:raise ValueError('Expected one SDF world')
    w=worlds[0]
    if w.findall('include') or w.findall('actor') or w.findall('frame'):
        raise ValueError('Unsupported additional SDF world entities')
    shapes=[];planes=[]
    for m in w.findall('model'):
        if (m.findtext('static','false').strip().lower() not in ('true','1') or
            m.findall('include') or m.findall('model') or m.findall('joint') or m.findall('frame')):
            raise ValueError('Only static, nonnested SDF models with ordinary poses supported')
        for l in m.findall('link'):
            for i,col in enumerate(l.findall('collision')):
                g=col.find('geometry');T=pose(m)@pose(l)@pose(col)
                name=f'{m.get("name")}::{l.get("name")}:{i}'
                if g is not None and g.find('plane') is not None:
                    n=vec(g.findtext('plane/normal'))
                    if np.linalg.norm(n)<1e-12:raise ValueError('Invalid ground plane normal')
                    n/=np.linalg.norm(n)
                    planes.append((name,T[:3,3],T[:3,:3]@n))
                elif g is not None and g.find('mesh') is not None:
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
    if not shapes or not planes:raise ValueError('Missing environment collision shapes/ground plane')
    return shapes,planes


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
        self.contact_pair=[]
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
                self.contact_pair.append(A.link=='massage_tool' and B.name.startswith('human_back_target::back_surface:'))
        self.a,self.b=np.array(self.pairs).T
        self.margin=np.asarray(self.margin);self.contact_pair=np.array(self.contact_pair)
        self.world=np.array([self.shapes[j].group<0 for _,j in self.pairs])
        self.dims=np.array([s.dims for s in self.shapes]);self.kind=np.array([s.kind for s in self.shapes])
        self.world_margin=world_margin

    def evaluate(self,W,allow_tool_contact=False):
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
        gap=np.max(gaps,axis=1);use=~self.contact_pair if allow_tool_contact else np.ones(len(a),bool)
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
        world=float(min(np.min(gap[use&self.world]),min(plane_gap,default=float('inf'))))
        selfclear=float(np.min(gap[use&~self.world]))
        return world,selfclear,fails


def rows_csv(path):
    d=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True))
    t=np.asarray(d['time_s'],float)
    q=np.column_stack([d[f'q{i}_rad'] for i in range(1,4)])
    tcp=np.column_stack([d[f'tcp_{x}_m'] for x in 'xyz'])
    center=np.column_stack([d[f'center_target_{x}_m'] for x in 'xyz'])
    if len(t)<2 or abs(t[0])>1e-9 or np.any(np.diff(t)<=0) or not np.isfinite(np.c_[t,q,tcp,center]).all() or not np.all(d['pass']==1):
        raise ValueError(f'Invalid/failed contact-planner CSV: {path}')
    return t,q,tcp,center


def quintic(q0,q1,duration,hz):
    t=np.linspace(0,duration,int(np.ceil(duration*hz))+1)
    u=t/duration;s=10*u**3-15*u**4+6*u**5
    ds=(30*u**2-60*u**3+30*u**4)/duration
    return t,q0+s[:,None]*(q1-q0),ds[:,None]*(q1-q0)


def verify_digest(report,path):
    hashes=[v for k,v in report['input_sha256'].items() if Path(k).name==path.name]
    if digest(path) not in hashes:raise ValueError(f'{path} does not match contact-plan input SHA256')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--urdf',type=Path,required=True)
    ap.add_argument('--sdf',type=Path,required=True)
    ap.add_argument('--geometry',type=Path,required=True)
    ap.add_argument('--contact-plan',type=Path,required=True)
    ap.add_argument('--hover',type=Path,required=True)
    ap.add_argument('--descent',type=Path,help='Optional independent geometry-only descent check')
    ap.add_argument('--contact',type=Path,help='Optional nominal contact stroke; only the intentional sphere/ellipsoid pair is exempt')
    ap.add_argument('--home-q',type=float,nargs=3,default=[0.,0.,0.])
    ap.add_argument('--approach-duration',type=float,default=20.)
    ap.add_argument('--return-duration',type=float,default=20.)
    ap.add_argument('--hz',type=float,default=100.)
    ap.add_argument('--condition-limit',type=float,default=100.)
    ap.add_argument('--joint-margin-rad',type=float,default=.05)
    ap.add_argument('--world-margin-m',type=float,default=.005)
    ap.add_argument('--self-margin-m',type=float,default=.001)
    ap.add_argument('--max-joint-speed',type=float,default=.25)
    ap.add_argument('--out',type=Path,default=Path('results/approach_plan'))
    ap.add_argument('--plot',action='store_true',help='Save screening diagnostic plot (matplotlib)')
    ap.add_argument('--scan-all',action='store_true',help='Continue after failed samples (slower)')
    a=ap.parse_args()
    values=[a.approach_duration,a.return_duration,a.hz,a.condition_limit,a.joint_margin_rad,a.world_margin_m,a.self_margin_m,a.max_joint_speed,*a.home_q]
    if not np.isfinite(values).all() or min(values[:8])<=0 or a.condition_limit<=1 or max(a.approach_duration,a.return_duration)*a.hz>100000:
        ap.error('Invalid limits or sample count')
    if bool(a.descent)!=bool(a.contact):ap.error('Provide both --descent and --contact or neither')
    plan=json.loads(a.contact_plan.read_text());geo=json.loads(a.geometry.read_text())
    if plan['result']!='PASS' or plan['dof']!=3:raise ValueError('Require passing 3-DOF contact plan')
    verify_digest(plan,a.urdf);verify_digest(plan,a.geometry)
    radii,Te=surface_geometry(a.sdf,'human_back_target','back_surface')
    if not np.allclose(radii,geo['radii_m'],atol=1e-10) or not np.allclose(Te,geo['world_from_ellipsoid'],atol=1e-10):
        raise ValueError('SDF surface differs from geometry.json')
    robot=Robot(a.urdf,plan['joint_names'])
    if not np.isclose(robot.radius,plan['sphere_radius_m'],atol=1e-10):raise ValueError('Tool radius differs from contact plan')
    W,p,c,Jt,Jc=robot.fk(np.zeros(3))
    if not np.allclose(W['tcp'][:3,:3].T@(c-p),plan['sphere_center_offset_in_tcp_m'],atol=1e-8):
        raise ValueError('Tool offset differs from contact plan')
    scene,planes=read_world(a.sdf)
    checker=Screen(robot,scene,planes,a.world_margin_m,a.self_margin_m)
    if np.count_nonzero(checker.contact_pair)!=1:raise ValueError('Expected one intended sphere/ellipsoid collision pair')
    t,q,pt,ct=rows_csv(a.hover)
    def validate_csv(label,t,q,pt,ct,h):
        stage=plan['stages'][label]
        if len(t)!=stage['samples'] or not np.allclose(q[0],stage['first_q_rad'],atol=1e-7) or not np.allclose(q[-1],stage['last_q_rad'],atol=1e-7):
            raise ValueError(f'{label} CSV does not match contact plan')
        # Independent FK check and verify centre targets are on the intended
        # ellipsoid offset using the actual surface/normal fields.
        for qi,pti,ci in zip(q,pt,ct):
            _,p,c,_,_=robot.fk(qi)
            if np.linalg.norm(p-pti)>1e-5 or np.linalg.norm(c-ci)>1e-5:
                raise ValueError(f'{label} CSV fails independent URDF FK comparison')
        file={'hover':a.hover,'descent':a.descent,'contact':a.contact}[label]
        raw=np.atleast_1d(np.genfromtxt(file,delimiter=',',names=True))
        ps=np.column_stack([raw[f'surface_{x}_m'] for x in 'xyz'])
        n=np.column_stack([raw[f'normal_{x}'] for x in 'xyz'])
        local=(ps-Te[:3,3])@Te[:3,:3]
        nr=(local/radii**2)@Te[:3,:3].T;nr/=np.linalg.norm(nr,axis=1)[:,None]
        if (not np.isfinite(np.c_[ps,n]).all() or not np.allclose(np.sum((local/radii)**2,axis=1),1,atol=1e-6)
            or not np.allclose(nr,n,atol=1e-6) or not np.allclose(ct,ps+(robot.radius+np.asarray(h))[:,None]*n,atol=1e-6)):
            raise ValueError(f'{label} surface/normal/clearance validation failed')
    validate_csv('hover',t,q,pt,ct,np.full(len(t),plan['hover_clearance_m']))
    home=np.array(a.home_q);_,_,_,Jh,_=robot.fk(home);home_det=float(np.linalg.det(Jh))
    det_sign=np.sign(home_det)
    if det_sign==0 or not np.isfinite(home_det):raise ValueError('Singular home')
    a.out.mkdir(parents=True,exist_ok=True)
    (a.out/'approach_plan.json').write_text(json.dumps({'result':'RUNNING','warning':'Not executable until completed'},indent=2))
    t0,q0,v0=quintic(home,q[0],a.approach_duration,a.hz)
    tr,qr,vr=quintic(q[-1],home,a.return_duration,a.hz)
    stages=[('approach',t0,q0,v0,False),('hover',t,q,np.gradient(q,t,axis=0),False),('return',tr,qr,vr,False)]
    if a.contact:
        td,qd,pd,cd=rows_csv(a.descent);tc,qc,pc,cc=rows_csv(a.contact)
        u=td/td[-1];scale=10*u**3-15*u**4+6*u**5
        validate_csv('descent',td,qd,pd,cd,plan['hover_clearance_m']*(1-scale))
        validate_csv('contact',tc,qc,pc,cc,np.zeros(len(tc)))
        if not np.allclose(qd[0],q[0],atol=1e-6) or not np.allclose(qd[-1],qc[0],atol=1e-6):raise ValueError('Discontinuous descent/contact joint branch')
        # For descent verify intended tool pair through analytical offset rather
        # than demanding positive 5 mm clearance at the intended tangent point.
        stages += [('descent_geometry_only',td,qd,np.gradient(qd,td,axis=0),True),
                   ('contact_geometry_only',tc,qc,np.gradient(qc,tc,axis=0),True)]
    result={};all_records={}
    for label,ts,qs,vs,is_contact in stages:
        print(f'Checking {label}: {len(ts)} samples...',flush=True)
        record=[];first_failure=None;mins=[float('inf')]*3;maxcs=[0.,0.];fail_count=0
        # A determinant sign change is a mathematical topological obstruction
        # for a nonsingular 3x3 Cartesian task, even between sampled states.
        endpoints=[float(np.linalg.det(robot.fk(qi)[3])) for qi in (qs[0],qs[-1])]
        endpoint_branch_ok=all(np.sign(x)==det_sign for x in endpoints)
        for i,(ti,qi,vi) in enumerate(zip(ts,qs,vs)):
            W,p,c,Jt,Jc=robot.fk(qi);kt,kc=np.linalg.cond(Jt),np.linalg.cond(Jc);det=float(np.linalg.det(Jt))
            jm=float(np.min(np.minimum(qi-robot.lo,robot.hi-qi)))
            world,selfgap,fail=checker.evaluate(W,allow_tool_contact=is_contact)
            why=[]
            if not np.isfinite(kt) or not np.isfinite(kc) or max(kt,kc)>a.condition_limit:why.append('jacobian_condition')
            if np.sign(det)!=det_sign:why.append('different_TCP_determinant_branch')
            if jm<a.joint_margin_rad-1e-9:why.append('joint_margin')
            if np.any(abs(vi)>np.minimum(robot.vmax,a.max_joint_speed)+1e-8):why.append('joint_velocity')
            if fail:why.append('collision_or_clearance')
            if why:
                fail_count+=1
                if first_failure is None:first_failure=dict(sample=i,time_s=float(ti),q_rad=qi.tolist(),reasons=why,pairs=fail)
            mins=np.minimum(mins,[world,selfgap,jm]);maxcs=np.maximum(maxcs,[kt,kc])
            quat=Rotation.from_matrix(W['tcp'][:3,:3]).as_quat()
            record.append([ti,*qi,*vi,*p,*quat,*c,world,selfgap,jm,kt,kc,det,int(not why)])
            if why and not a.scan_all:break
        passed=not fail_count and endpoint_branch_ok and len(record)==len(ts)
        result[label]=dict(result='PASS' if passed else 'FAIL',planned_samples=len(ts),checked_samples=len(record),
                           failed_samples_checked=fail_count,first_failure=first_failure,
                           endpoint_tcp_det=endpoints,endpoint_branch_matches_home=bool(endpoint_branch_ok),
                           min_world_separation_bound_m=float(mins[0]),min_self_separation_bound_m=float(mins[1]),
                           min_joint_margin_rad=float(mins[2]),max_tcp_condition=float(maxcs[0]) if np.isfinite(maxcs[0]) else None,
                           max_center_condition=float(maxcs[1]) if np.isfinite(maxcs[1]) else None)
        all_records[label]=record
        print(json.dumps(result[label],indent=2),flush=True)
    good=all(x['result']=='PASS' for x in result.values())
    report=dict(result='PASS' if good else 'FAIL',joint_names=robot.names,home_q_rad=home.tolist(),
                home_tcp_det=home_det,condition_limit=a.condition_limit,world_margin_m=a.world_margin_m,self_margin_m=a.self_margin_m,
                input_sha256={str(x):digest(x) for x in [a.urdf,a.sdf,a.geometry,a.contact_plan,a.hover]+([a.descent,a.contact] if a.contact else [])+mesh_input_paths(a.sdf)},
                collision_exclusions=[list(x) for x in checker.excluded]+[['base_plate','ground_plane','intentional support interface']],
                intentional_contact_exemption='Only tool sphere versus ellipsoid for verified descent/contact offsets',
                stages=result,warning='Offline sampled primitive geometry only; no continuous swept-volume, dynamics, tracking, spawn pose or Gazebo collision-filter validation. Same rigid group and explicit mounting/support interfaces excluded. Positive projection gap is a lower bound, not an exact distance. No commands were sent.')
    (a.out/'approach_plan.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    columns=['time_s']+[f'q{i}_rad' for i in range(1,4)]+[f'qd{i}_rad_s' for i in range(1,4)]+[f'tcp_{x}_m' for x in 'xyz']+[f'tcp_q{x}' for x in 'xyzw']+[f'center_{x}_m' for x in 'xyz']+['world_sep_bound_m','self_sep_bound_m','joint_margin_rad','tcp_condition','center_condition','tcp_det','pass']
    for label,recs in all_records.items():
        with (a.out/f'{label}_screening.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(columns);w.writerows(recs)
    if a.plot:
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(len(all_records),2,figsize=(11,3*len(all_records)),squeeze=False)
        idx={name:i for i,name in enumerate(columns)}
        for row,(label,recs) in zip(axes,all_records.items()):
            v=np.asarray(recs,float);tt=v[:,0]
            row[0].plot(tt,1000*v[:,idx['world_sep_bound_m']],label='World')
            row[0].plot(tt,1000*v[:,idx['self_sep_bound_m']],label='Self')
            row[0].axhline(1000*a.world_margin_m,color='C0',ls=':',label='World guard')
            row[0].axhline(1000*a.self_margin_m,color='C1',ls=':',label='Self guard')
            row[0].set(title=f'{label}: {result[label]["result"]}',ylabel='Separation lower bound [mm]',xlabel='Stage time [s]')
            row[1].plot(tt,v[:,idx['tcp_condition']],label='TCP')
            row[1].plot(tt,v[:,idx['center_condition']],label='Sphere center')
            row[1].axhline(a.condition_limit,color='r',ls=':',label='Guard')
            row[1].set(ylabel='Jacobian condition',xlabel='Stage time [s]')
            for ax in row:ax.grid(alpha=.25);ax.legend(fontsize=8)
        fig.suptitle(f'Massage approach geometry screening — {report["result"]}')
        fig.tight_layout();fig.savefig(a.out/'approach_screening.png',dpi=180);plt.close(fig)
    print('OVERALL',report['result'],'; see',a.out/'approach_plan.json')
    return 0 if good else 1


if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,KeyError,AttributeError,TypeError,OSError,ET.ParseError) as exc:sys.exit(f'ERROR: {exc}')
