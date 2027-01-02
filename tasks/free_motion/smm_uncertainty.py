#!/usr/bin/env python3
"""Reproducible Gazebo-only SMM plant perturbation and disturbance experiment."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import random
import shutil
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone

PLUGIN = 'smm::JointDisturbance'
RUNTIME = ('nominal_robot.urdf', 'plant_robot.urdf', 'plant_manifest.json',
           'joints.tsv', 'status', 'arm', 'lease', 'stop', 'disturbance.csv', 'pid', 'live_link_inertia.csv', 'disturbance_profile.tsv')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, value):
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(value)
    os.replace(tmp, path)


def dump(path, obj):
    write(path, json.dumps(obj, indent=2, sort_keys=True, allow_nan=False) + '\n')


def config(case):
    case = Path(case).expanduser().resolve()
    c = json.loads((case/'case.json').read_text())
    require(c.get('schema') == 3, 'Old uncertainty case; prepare a new N-DOF case')
    require(c['case_dir'] == str(case), 'Case was moved; prepare a new case')
    require(sha(case/'world.sdf') == c['world_sha256'], 'Case world changed')
    require(sha(c['plugin']) == c['plugin_sha256'], 'Plugin changed; prepare a new case')
    require(sha(__file__) == c['tool_sha256'], 'Uncertainty script changed; prepare a new case')
    return case, c


def nominal_hashes(data_dir):
    # Generated controller configuration differs legitimately between ON and OFF.
    return {f.name: sha(f) for f in sorted(Path(data_dir).iterdir())
            if f.is_file() and f.suffix in ('.yaml', '.yml', '.xacro')
            and not f.name.startswith('generated_')}


def prepare(a):
    case = a.out.expanduser().resolve()
    source = a.world.expanduser().resolve()
    plugin = a.plugin.expanduser().resolve()
    require(plugin.is_file(), 'Build the Gazebo plugin first')
    require(math.isfinite(a.mass_percent) and 0 <= a.mass_percent <= 50,
            'Mass percentage must be in [0,50]')
    require(bool(a.joint_amplitudes) and all(math.isfinite(x) and 0 <= x <= 1 for x in a.joint_amplitudes),
            'Disturbance amplitudes must be in [0,1] Nm (simulation only)')
    require(0 <= a.seed < 2**32, 'Seed must be an unsigned 32-bit integer')
    require(0 <= a.disturbance_seed < 2**32, 'Disturbance seed must be an unsigned 32-bit integer')
    require(math.isfinite(a.disturbance_update_s) and .05 <= a.disturbance_update_s <= 30.,
            'Disturbance update interval must be in [0.05,30] simulation seconds')
    xml = ET.parse(source)
    worlds = xml.getroot().findall('world')
    require(len(worlds) == 1, 'Expected one SDF world')
    w = worlds[0]
    require(not any(p.get('name') == PLUGIN for p in w.findall('plugin')), 'Already perturbed world')
    # This harness is deliberately limited to the empty benchmark world.
    require(not w.findall('include') and not w.findall('actor') and
            all(m.get('name') == 'ground_plane' for m in w.findall('model')),
            'Only the empty benchmark world is supported')
    case.mkdir(parents=True, exist_ok=False)
    p = ET.SubElement(w, 'plugin', filename=str(plugin), name=PLUGIN)
    ET.SubElement(p, 'case_dir').text = str(case)
    ET.SubElement(p, 'robot_name').text = a.robot_name
    xml.write(case/'world.sdf', encoding='utf-8', xml_declaration=True)
    dump(case/'case.json', dict(schema=3, case_dir=str(case), robot_name=a.robot_name,
         source_world=str(source), source_world_sha256=sha(source),
         world_sha256=sha(case/'world.sdf'), plugin=str(plugin), plugin_sha256=sha(plugin), tool_sha256=sha(__file__),
         mass_percent=a.mass_percent, mass_mode=a.mass_mode, mass_seed=a.seed,
         joint_amplitudes_Nm=a.joint_amplitudes, disturbance_seed=a.disturbance_seed,
         disturbance_update_s=a.disturbance_update_s,
         profile='independent per-joint RNG streams indexed by active joint order, bounded uniform targets, cosine interpolation and smooth endpoint taper; entire task'))
    print(case)


def validate_joint_names(names):
    """Runtime active joint order is authoritative, never a compiled DOF."""
    require(isinstance(names,(list,tuple)) and bool(names) and
            all(isinstance(n,str) and n and not any(ch.isspace() for ch in n)
                for n in names) and len(set(names))==len(names),
            'Expected a nonempty ordered list of unique active joint names')
    return list(names)


def resolve_amplitudes(requested, names):
    """One bound broadcasts to N, or supply exactly N ordered bounds."""
    names=validate_joint_names(names)
    require(isinstance(requested,(list,tuple)) and len(requested) in (1,len(names)),
            f'Expected one disturbance bound or {len(names)} ordered bounds for {names}')
    require(all(math.isfinite(v) and 0 <= v <= 1 for v in requested),
            'Disturbance amplitude must be in [0,1] Nm (simulation only)')
    return [float(requested[0])]*len(names) if len(requested)==1 else list(map(float,requested))


def make_profile(c, duration, amplitudes):
    """N-DOF random targets on an absolute sim-time grid.
    One RNG stream per joint index, so extending N preserves the existing
    streams when their indices, seeds and amplitude bounds are unchanged.
    No anatomy, geometry, reference path or stage is used.
    """
    dt = float(c['disturbance_update_s'])
    require(math.isfinite(dt) and .05 <= dt <= 30., 'Invalid disturbance interval')
    require(math.isfinite(duration) and duration > 0, 'Invalid task duration')
    dof=len(amplitudes)
    require(dof>0 and all(math.isfinite(v) and 0<=v<=1 for v in amplitudes),
            'Invalid resolved N-DOF amplitudes')
    n=math.ceil(duration/dt)+1
    # Resource cap on total cells, not on the number of robot joints itself.
    require(2 <= n <= 100000 and n*dof <= 2000000,'Disturbance profile too large')
    streams=[random.Random((int(c['disturbance_seed'])<<32)|j) for j in range(dof)]
    return [[0.]*dof]+[[rng.uniform(-amp,amp) for rng,amp in zip(streams,amplitudes)]
                         for _ in range(n-1)]


def sample_profile(knots, dt, duration, t):
    """Match the C++ sampler exactly, including the final smooth fade."""
    if t <= 0. or t >= duration:
        return [0.]*len(knots[0])
    x = t/dt
    k = min(math.floor(x), len(knots)-2)
    u = min(1., max(0., x-k))
    w = .5*(1.-math.cos(math.pi*u))
    # Fade over at most the final interval; short tasks can still start and end at zero.
    v = min(1., (duration-t)/dt)
    taper = .5*(1.-math.cos(math.pi*v))
    return [(lo+(hi-lo)*w)*taper for lo,hi in zip(knots[k],knots[k+1])]


def perturb(xml, c, names):
    names=validate_joint_names(names)
    amps=resolve_amplitudes(c['joint_amplitudes_Nm'],names)
    root = ET.fromstring(xml)
    require(root.tag == 'robot', 'Expected expanded URDF robot')
    rng = random.Random(c['mass_seed'])
    scales = {}
    links = sorted(root.findall('link'), key=lambda el: el.get('name'))
    for link in links:
        inertial = link.find('inertial')
        if inertial is None:
            continue
        mass, inertia = inertial.find('mass'), inertial.find('inertia')
        require(mass is not None and inertia is not None, 'Incomplete inertial')
        m = float(mass.get('value'))
        require(math.isfinite(m) and m > 0, 'Nonpositive link mass')
        p = c['mass_percent']/100
        delta = rng.uniform(-p,p) if c['mass_mode'] == 'random' else p
        f = 1 + delta
        mass.set('value', format(m*f, '.17g'))
        for k in ('ixx','ixy','ixz','iyy','iyz','izz'):
            v = float(inertia.attrib[k])
            require(math.isfinite(v), 'Nonfinite inertia')
            inertia.set(k, format(v*f, '.17g'))
        scales[link.get('name')] = dict(scale=f, nominal_mass_kg=m, plant_mass_kg=m*f)
    require(scales, 'No inertial links')
    byname = {j.get('name'): j for j in root.findall('joint')}
    axes = []
    for name, amp in zip(names, amps):
        require(name in byname, f'Active joint absent from URDF: {name}')
        j = byname[name]
        require(j.get('type') in ('revolute','continuous'), 'Only revolute joints supported')
        child = j.find('child').get('link')
        axis = [float(x) for x in j.find('axis').get('xyz').split()]
        norm = math.sqrt(sum(x*x for x in axis))
        require(len(axis)==3 and math.isfinite(norm) and norm>1e-12, 'Invalid joint axis')
        require(not any(ch.isspace() for ch in name+child), 'Invalid joint/link name')
        axes.append([name, child, *(x/norm for x in axis), amp])
    return ET.tostring(root, encoding='unicode'), scales, axes


def plant(a):
    import yaml
    case, c = config(a.case)
    require(Path(a.world).resolve() == case/'world.sdf', 'Launch must use case/world.sdf')
    require(a.robot_name == c['robot_name'], 'Robot name differs from case')
    require(not any((case/f).exists() for f in RUNTIME),
            'Case has previous run artifacts; stop Gazebo and reset first')
    data_dir = Path(a.data_dir).resolve()
    names = yaml.safe_load((data_dir/'active_joint_names.yaml').read_text())
    if isinstance(names, dict):
        names = next((names[k] for k in ('active_joint_names','joint_names','joints') if k in names), None)
    names=validate_joint_names(names)
    xml = sys.stdin.read()
    new, scales, axes = perturb(xml,c,names)
    hashes = nominal_hashes(data_dir)
    require(hashes, 'No nominal synthesis input files')
    write(case/'nominal_robot.urdf',xml)
    write(case/'plant_robot.urdf',new)
    write(case/'joints.tsv',''.join(' '.join(map(str,j))+'\n' for j in axes))
    dump(case/'plant_manifest.json',dict(case_sha256=sha(case/'case.json'),
         nominal_urdf_sha256=sha(case/'nominal_robot.urdf'), plant_urdf_sha256=sha(case/'plant_robot.urdf'),
         nominal_data_dir=str(data_dir), nominal_synthesis_sha256=hashes,
         dof=len(names), joint_names=names, resolved_joint_amplitudes_Nm=[j[-1] for j in axes],
         joint_table_sha256=sha(case/'joints.tsv'), link_scales=scales))
    require(nominal_hashes(data_dir)==hashes,'Nominal model changed during perturbation')
    sys.stdout.write(new)


def reset(a):
    case, _ = config(a.case)
    pidfile = case/'pid'
    if pidfile.exists():
        pid = int(pidfile.read_text())
        try:
            os.kill(pid,0)
        except ProcessLookupError:
            pass
        except PermissionError:
            raise RuntimeError('Gazebo process may still be alive')
        else:
            raise RuntimeError(f'Gazebo plugin process {pid} still exists. Stop the entire launch first.')
    old = [f for f in RUNTIME if (case/f).exists()]
    if old:
        dst = case/'history'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        dst.mkdir(parents=True)
        for f in old:
            shutil.move(case/f,dst/f)
        print('Previous session archived at',dst)
    else:
        print('Case already clean')


def is_perturbed_world(world):
    return any(p.get('name')==PLUGIN for p in ET.parse(world).getroot().findall('./world/plugin'))


class Experiment:
    """Used only by the benchmark; does not interact with its reference/control law."""
    def __init__(self, path, world, data_dir, xml, names, out):
        self.case, self.c = config(path)
        require(Path(world).resolve()==self.case/'world.sdf','Benchmark must use case/world.sdf')
        self.p = json.loads((self.case/'plant_manifest.json').read_text())
        require(self.p['case_sha256']==sha(self.case/'case.json'),'Case manifest mismatch')
        require(hashlib.sha256(xml.encode()).hexdigest()==self.p['plant_urdf_sha256'],
                'Live robot_description is not the prepared perturbed plant')
        require(sha(self.case/'nominal_robot.urdf')==self.p['nominal_urdf_sha256'] and
                sha(self.case/'plant_robot.urdf')==self.p['plant_urdf_sha256'] and
                sha(self.case/'joints.tsv')==self.p['joint_table_sha256'],'Plant artifacts changed')
        require(str(Path(data_dir).resolve())==self.p['nominal_data_dir'] and
                nominal_hashes(data_dir)==self.p['nominal_synthesis_sha256'],
                'Nominal controller data changed')
        names=validate_joint_names(names)
        require(names==self.p['joint_names'] and len(names)==self.p['dof'],'Live joint order/DOF mismatch')
        self.names=names
        self.dof=len(names)
        self.amplitudes=resolve_amplitudes(self.c['joint_amplitudes_Nm'],names)
        require(self.amplitudes==self.p['resolved_joint_amplitudes_Nm'],'Resolved amplitude mismatch')
        self.out=Path(out)/'uncertainty'
        self.out.mkdir()
        self.armed=False
        self.closed=False
        self.last=-math.inf
        self.start=None
        self.end=None
        for f in ('case.json','plant_manifest.json','nominal_robot.urdf','plant_robot.urdf','joints.tsv'):
            shutil.copy2(self.case/f,self.out/f)

    def status(self):
        path=self.case/'status'
        s=path.read_text().strip() if path.exists() else ''
        require(not s.startswith('FAULT'),s or 'Plugin fault')
        return s

    def ready(self):
        return self.status()=='READY'

    def prepare_profile(self, duration):
        self.knots=make_profile(self.c,duration,self.amplitudes)
        self.duration=float(duration)
        dt=float(self.c['disturbance_update_s'])
        content=f'{dt:.17g} {duration:.17g} {len(self.knots)} {self.dof}\n'
        content+=''.join(' '.join(format(v,'.17g') for v in row)+'\n' for row in self.knots)
        write(self.case/'disturbance_profile.tsv',content)
        self.profile_sha256=sha(self.case/'disturbance_profile.tsv')

    def arm(self, sim, task_start, duration):
        require(self.ready(),'Disturbance plugin not READY')
        require(not (self.case/'arm').exists(),'Case is already armed')
        require(duration > 0 and task_start > sim,'Task must start after arm handshake')
        require(getattr(self,'duration',None)==duration,'Prepare the full-task random profile first')
        require(sha(self.case/'disturbance_profile.tsv')==self.profile_sha256,'Random profile changed')
        self.start=task_start
        self.end=task_start+duration
        write(self.case/'lease',f'{sim+0.5:.9f}\n')
        write(self.case/'arm',f'{task_start:.9f} {duration:.9f}\n')
        self.last=sim
        self.armed=True

    def tick(self,sim):
        if not self.armed or sim-self.last<.1:
            return
        write(self.case/'lease',f'{sim+0.5:.9f}\n')
        s=self.status()
        require(s in ('READY','ARMED','DONE'),'Missing disturbance status')
        if sim>self.start+.5:
            require(s in ('ARMED','DONE'),'Disturbance plugin did not arm')
        if sim>self.end+.5:
            require(s=='DONE','Disturbance plugin did not finish')
        self.last=sim

    def finish(self):
        require(self.status()=='DONE','Disturbance experiment did not complete')
        require((self.case/'live_link_inertia.csv').is_file(),'Missing live Gazebo inertia snapshot')
        import csv
        with (self.case/'disturbance.csv').open() as f:
            reader=csv.DictReader(f)
            require(reader.fieldnames==['sim_time_s','task_time_s']+
                    [f'disturbance_j{i}_Nm' for i in range(1,self.dof+1)],
                    'Disturbance CSV columns do not match runtime DOF')
            rows=list(reader)
        require(len(rows)>1,'No disturbance telemetry')
        times=[float(r['task_time_s']) for r in rows]
        require(0<=times[0]<=.02 and abs(times[-1]-self.duration)<=.02,
                'Disturbance log does not span full task')
        require(all(0<b-a<=.02 for a,b in zip(times,times[1:])), 'Disturbance log gap')
        require(sha(self.case/'disturbance_profile.tsv')==self.profile_sha256,'Random profile changed during task')
        for r,t in zip(rows,times):
            expected=sample_profile(self.knots,self.c['disturbance_update_s'],self.duration,t)
            require(abs(float(r['sim_time_s'])-self.start-t)<1e-6,'Inconsistent disturbance clock')
            for i,value in enumerate(expected,1):
                require(math.isclose(float(r[f'disturbance_j{i}_Nm']),value,
                                     rel_tol=1e-7,abs_tol=1e-9),'Logged torque differs from random profile')
        self.close()
        return dict(case_sha256=sha(self.case/'case.json'),
                    plant_manifest=self.p, start_sim_s=self.start,
                    end_sim_s=self.end, disturbance_samples=len(rows),
                    duration_s=self.duration, profile_sha256=self.profile_sha256, dof=self.dof,
                    joint_names=self.names, resolved_joint_amplitudes_Nm=self.amplitudes)

    def close(self):
        if self.closed:return
        if self.armed:
            write(self.case/'stop','stop\n')
            # Give an active simulator time to close its buffered log on abort.
            deadline=time.monotonic()+1.
            while time.monotonic()<deadline:
                p=self.case/'status'
                if p.exists() and (p.read_text().strip()=='DONE' or p.read_text().startswith('FAULT')):
                    break
                time.sleep(.025)
        for f in ('status','disturbance.csv','arm','live_link_inertia.csv','disturbance_profile.tsv'):
            if (self.case/f).exists():
                shutil.copy2(self.case/f,self.out/f)
        self.closed=True


def verify_pair(first, second):
    """Task/controller-independent check of paired N-DOF plant and forcing inputs.
    Each path is a run directory or its uncertainty subdirectory.
    Does not certify that task references/controller parameters match.
    """
    def folder(path):
        path=Path(path).expanduser().resolve()
        return path/'uncertainty' if (path/'uncertainty').is_dir() else path
    u,v=folder(first),folder(second)
    for name in ('case.json','plant_manifest.json','disturbance_profile.tsv',
                 'nominal_robot.urdf','plant_robot.urdf','joints.tsv','live_link_inertia.csv'):
        require((u/name).is_file() and (v/name).is_file(),f'Missing pair artifact: {name}')
        require(sha(u/name)==sha(v/name),f'Uncertainty pair mismatch: {name}')
    p=json.loads((u/'plant_manifest.json').read_text())
    c=json.loads((u/'case.json').read_text())
    require(c.get('schema')==3,'Expected N-DOF uncertainty artifacts')
    names=validate_joint_names(p['joint_names'])
    amps=resolve_amplitudes(c['joint_amplitudes_Nm'],names)
    require(p['dof']==len(names) and p['resolved_joint_amplitudes_Nm']==amps,
            'Invalid runtime pair DOF or bounds')
    with (u/'disturbance_profile.tsv').open() as f:
        dt,T,knots,dof=f.readline().split()
    require(int(dof)==len(names),'Profile DOF does not match manifest')
    print(f'UNCERTAINTY PAIR MATCH: {len(names)} DOF, {float(T):g} sim s, {int(knots)} random targets')
    return {'dof':len(names),'joint_names':names,'duration_s':float(T),
            'profile_sha256':sha(u/'disturbance_profile.tsv')}


def verify_pair_cli(a):
    verify_pair(a.first,a.second)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    sp=ap.add_subparsers(dest='operation',required=True)
    p=sp.add_parser('prepare')
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--world',type=Path,required=True)
    p.add_argument('--plugin',type=Path,required=True)
    p.add_argument('--robot-name',default='smm')
    p.add_argument('--mass-percent',type=float,default=5)
    p.add_argument('--mass-mode',choices=['random','positive'],default='random')
    p.add_argument('--seed','--mass-seed',dest='seed',type=int,default=42,help='Seed of static plant uncertainty')
    p.add_argument('--disturbance-seed',type=int,default=1234,help='Independent seed of time-varying disturbances')
    p.add_argument('--disturbance-update-s',type=float,default=1.,help='Time between random torque targets [sim s]')
    p.add_argument('--joint-amplitudes','--joint-amplitude',nargs='+',type=float,default=[0.],metavar='NM',
                   help='One bound broadcasts to every active joint; or supply N bounds in runtime joint order')
    p=sp.add_parser('plant')
    p.add_argument('--case',required=True)
    p.add_argument('--world',required=True)
    p.add_argument('--robot-name',required=True)
    p.add_argument('--data-dir',required=True)
    p=sp.add_parser('reset')
    p.add_argument('--case',required=True)
    p=sp.add_parser('verify-pair',help='Verify identical plant and forcing across two N-DOF runs')
    p.add_argument('first',type=Path)
    p.add_argument('second',type=Path)
    a=ap.parse_args()
    try:
        {'prepare':prepare,'plant':plant,'reset':reset,'verify-pair':verify_pair_cli}[a.operation](a)
    except Exception as e:
        print('SMM uncertainty ERROR:',e,file=sys.stderr)
        return 1
    return 0


if __name__=='__main__':
    sys.exit(main())
