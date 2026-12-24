#!/usr/bin/env python3
"""SMM U4 disturbance test. Simulation only. Run --help for options.
Uses Gazebo CLI for one-shot persistent wrench / clear commands; command
completion is not a physics acknowledgement. ROS samples are receipt-aligned.
"""
import argparse
import csv
import json
import math
import re
import subprocess
import time
from pathlib import Path

import numpy as np

CASES = {'A': (0., 20., 0.), 'B': (0., 15., 0.),
         'C': (0., 0., -15.), 'D': (0., 15., 0.)}
DELTA = np.array([.012, .048, -.00721110255])


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller', choices=['RIC-D', 'RIC-R6'])
    p.add_argument('--cases', nargs='+', choices=list(CASES), default=list(CASES))
    p.add_argument('--force', nargs=3, type=float, metavar=('FX','FY','FZ'),
                   help='Override the force vector for a single selected case')
    p.add_argument('--plot-only', type=Path, help='Plot existing run directory, including aborted runs')
    p.add_argument('--world', default='smm_world')
    p.add_argument('--discovery-timeout', type=float, default=45.,
                   help='Wall seconds to wait for Gazebo topics and the TCP link')
    p.add_argument('--model', default='smm')
    p.add_argument('--link', default='tcp_contact_link')
    p.add_argument('--namespace', default='/smm_cartesian_controller')
    p.add_argument('--baseline', type=float, default=2.)
    p.add_argument('--load', type=float, default=3.)
    p.add_argument('--recovery', type=float, default=4.)
    p.add_argument('--motion-delay', type=float, default=.10)
    p.add_argument('--sample-hz', type=float, default=100.)
    p.add_argument('--recovery-mm', type=float, default=.2)
    p.add_argument('--condition-limit', type=float, default=100.)
    p.add_argument('--stationary-guard-mm', type=float, default=30.)
    p.add_argument('--motion-guard-mm', type=float, default=120.)
    p.add_argument('--effort-limits', nargs=3, type=float, default=[80.,55.,55.])
    p.add_argument('--out', type=Path, default=Path('u4_results'))
    p.add_argument('--compare', nargs=2, type=Path, metavar=('RIC_D_DIR','RIC_R6_DIR'))
    p.add_argument('--show', action='store_true')
    a = p.parse_args()
    if not a.compare and not a.plot_only and not a.controller: p.error('--controller is required for a live test')
    if not math.isfinite(a.discovery_timeout) or a.discovery_timeout <= 0:
        p.error('--discovery-timeout must be positive and finite')
    if min(a.baseline,a.load,a.recovery) < .5 or a.sample_hz <= 0 or a.motion_delay < 0: p.error('invalid timing')
    if len(set(a.cases)) != len(a.cases) or ('D' in a.cases and a.cases[-1] != 'D'): p.error('cases must be unique; D must be last')
    if a.force is not None:
        if len(a.cases)!=1 or not np.isfinite(a.force).all() or np.linalg.norm(a.force)==0:
            p.error('--force requires exactly one case and a finite nonzero vector')
        CASES[a.cases[0]]=tuple(a.force)
    if not math.isfinite(a.stationary_guard_mm) or a.stationary_guard_mm<=0:
        p.error('--stationary-guard-mm must be positive and finite')
    return a


def cli(*args, timeout=15):
    r = subprocess.run(args, text=True, capture_output=True, timeout=timeout, check=True)
    return r.stdout


def discover(a):
    """Retry discovery before any wrench is published; fail closed."""
    base = f'/world/{a.world}/wrench'
    required = {base+'/persistent', base+'/clear'}
    deadline = time.monotonic() + a.discovery_timeout
    last_topics = []
    last_error = 'No discovery response yet'
    print(f'Waiting for Gazebo world {a.world!r} and wrench interfaces '
          f'({a.discovery_timeout:g} wall s timeout)...', flush=True)
    while time.monotonic() < deadline:
        try:
            remaining = deadline - time.monotonic()
            raw_topics = cli('gz', 'topic', '-l', timeout=min(10., remaining))
            last_topics = [line.strip() for line in raw_topics.splitlines() if line.strip()]
            missing = required - set(last_topics)
            if missing:
                last_error = 'Missing topics: ' + ', '.join(sorted(missing))
            else:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                raw = cli('gz', 'model', '-m', a.model, '--link',
                          timeout=min(15., remaining))
                links = re.findall(r'Link\s*\[(\d+)\]\s*\n\s*- Name:\s*([^\n]+)', raw)
                ids = [int(i) for i, name in links if name.strip() == a.link]
                if len(ids) == 1:
                    print(f'Gazebo discovery OK: {a.model}::{a.link} '
                          f'(entity {ids[0]})', flush=True)
                    return ids[0]
                last_error = f'Cannot uniquely discover {a.model}::{a.link}: {links}'
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            last_error = f'Gazebo CLI: {exc}'
            if getattr(exc, 'stderr', None):
                last_error += f' | {exc.stderr}'
        remaining = deadline - time.monotonic()
        if remaining > 0:
            time.sleep(min(1., remaining))
    raise RuntimeError(
        f'Gazebo discovery timed out after {a.discovery_timeout:g} wall s. '
        f'{last_error}\nLast discovered topics: {last_topics}\n'
        'Check that Gazebo is fully running, the world is correct, and '
        'the ApplyLinkWrench system and transport environment are available. '
        'No wrench was published by this run.')


def summarize(rows, events, a, case):
    if not rows or 'on' not in events or 'off' not in events: return {}
    t = np.array([r['t'] for r in rows]); on,off = events['on'],events['off']
    pos = np.array([[r[f'p_{k}_m'] for k in 'xyz'] for r in rows])
    err = np.array([[r[f'e_{k}_mm'] for k in 'xyz'] for r in rows])
    en = np.linalg.norm(err,axis=1)
    f = np.array(CASES[case]); u = f/np.linalg.norm(f)
    baseline_end=events.get('motion_request',events.get('on_request',on))
    base = (t >= max(0., baseline_end-.5)) & (t < baseline_end)
    load_end=events.get('off_request',off)
    loaded = (t>=on)&(t<load_end); tail=loaded&(t>=load_end-.5)
    if not (base.any() and loaded.any() and tail.any()): return {}
    p0 = pos[base].mean(axis=0); disp = (pos-p0)*1000
    proj = disp@u
    recovery = np.linalg.norm(disp,axis=1) if case!='D' else en
    threshold = a.recovery_mm if case!='D' else 1.
    rec = None
    # First continuous 0.3 s interval below threshold, using sampled data.
    start = None; prev = None
    for ti,di in zip(t,recovery):
        if ti < off: continue
        if di > threshold or (prev is not None and ti-prev>max(.05,3/a.sample_hz)):
            start=None
        if di<=threshold:
            if start is None: start=ti
            if ti-start>=.3: rec=float(start-off); break
        prev=ti
    tau = np.array([[r[f'tau{i}_Nm'] for i in range(1,4)] for r in rows])
    vel = np.array([[r[f'dq{i}_rad_s'] for i in range(1,4)] for r in rows])
    lim=np.array(a.effort_limits)
    out=dict(case=case, force_N=f.tolist(), load_duration_command_s=off-on,
             baseline_error_mm=float(en[base].mean()),
             peak_error_under_load_mm=float(en[loaded].max()),
             mean_error_last_0p5s_load_mm=float(en[tail].mean()),
             recovery_time_s=rec, recovery_threshold_mm=threshold,
             final_error_mm=float(en[-1]), max_condition=float(max(r['condition'] for r in rows)),
             peak_sampled_abs_torque_Nm=np.abs(tau).max(axis=0).tolist(),
             peak_sampled_abs_velocity_rad_s=np.abs(vel).max(axis=0).tolist(),
             fraction_samples_near_effort_limit=(np.abs(tau)>=.99*lim).mean(axis=0).tolist(),
             samples=len(rows), max_sample_gap_s=float(np.diff(t).max()) if len(t)>1 else None)
    if case!='D':
        out.update(peak_displacement_mm=float(np.linalg.norm(disp[loaded],axis=1).max()),
                   mean_displacement_along_force_last_0p5s_mm=float(proj[tail].mean()),
                   mean_displacement_norm_last_0p5s_mm=float(np.linalg.norm(disp[tail],axis=1).mean()))
        d=out['mean_displacement_along_force_last_0p5s_mm']
        out['apparent_stiffness_N_per_m']=float(np.linalg.norm(f)*1000/d) if d>.01 else None
    return out


def write_case(directory, case, rows, events, a, status, reason=None):
    if rows:
        with (directory/f'U4-{case}.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    result={'status':status,'reason':reason,'force_N':list(CASES[case]),
            'events_s':events,'metrics':summarize(rows,events,a,case) if status=='completed' else {}}
    if status!='completed' and rows:
        result['metrics']={'case':case,'force_N':list(CASES[case]),
            'max_recorded_error_mm':float(max(np.linalg.norm([r[f'e_{k}_mm'] for k in 'xyz']) for r in rows)),
            'last_recorded_error_mm':float(np.linalg.norm([rows[-1][f'e_{k}_mm'] for k in 'xyz'])),
            'samples':len(rows)}
    (directory/f'U4-{case}.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    return result


def run(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from geometry_msgs.msg import PoseStamped, Vector3Stamped, WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from rosgraph_msgs.msg import Clock
    import copy

    entity=discover(a)
    directory=a.out/a.controller
    directory.mkdir(parents=True,exist_ok=True)
    if any((directory/f'U4-{c}.json').exists() for c in a.cases):
        raise RuntimeError(f'Results already exist in {directory}; choose a fresh --out directory')
    rclpy.init(args=[])
    n=Node('u4_external_wrench_test')
    state={}; received={}; clock=[None]; clock_wall=[time.monotonic()]
    rows=[]; events={}; active=None; force=np.zeros(3); start_time=None; last_sample=None
    joint_names=[]; home=None; target=None; phase='idle'; pending_clear=False
    qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
    ns=a.namespace.rstrip('/')
    def cb(key):
        def save(msg): state[key]=msg; received[key]=time.monotonic()
        return save
    def clk(msg):
        v=msg.clock.sec+msg.clock.nanosec*1e-9
        if clock[0] is None or v!=clock[0]: clock_wall[0]=time.monotonic()
        clock[0]=v
    n.create_subscription(Clock,'/clock',clk,qos_profile_sensor_data)
    for key,typ,topic in [('p',PoseStamped,'current_cartesian_state'),('ref',PoseStamped,'desired_cartesian_state_out'),
                          ('e',Vector3Stamped,'cartesian_error_state'),('tau',JointState,'commanded_torque'),
                          ('cond',Float64,'jacobian_condition')]:
        n.create_subscription(typ,ns+'/'+topic,cb(key),qos)
    n.create_subscription(JointState,'/joint_states',cb('joint'),qos)
    n.create_subscription(WrenchStamped,ns+'/external_wrench',cb('sensor'),qos)
    pub=n.create_publisher(PoseStamped,ns+'/desired_cartesian_state',10)
    base=f'/world/{a.world}/wrench'
    clear_args=['gz','topic','-t',base+'/clear','-m','gz.msgs.Entity','-p',f'id: {entity}, type: LINK']
    def xyz(v): return np.array([v.x,v.y,v.z],dtype=float)
    def sample():
        nonlocal last_sample
        if active is None or clock[0] is None: return
        t=clock[0]-start_time
        if last_sample is not None and t-last_sample < 1/a.sample_hz-1e-8: return
        if t<0: raise RuntimeError('Simulation clock reset')
        if any(time.monotonic()-received[k]>5 for k in ('p','ref','e','tau','cond','joint')):
            raise RuntimeError('Feedback stale')
        p=xyz(state['p'].pose.position); r=xyz(state['ref'].pose.position); e=xyz(state['e'].vector)*1000
        if any(state[k].header.frame_id != 'world' for k in ('p','ref','e')):
            raise RuntimeError('Unexpected Cartesian frame (expected world)')
        jt=state['joint']; tt=state['tau']
        q=[jt.position[list(jt.name).index(j)] for j in joint_names]
        dq=[jt.velocity[list(jt.name).index(j)] for j in joint_names]
        tau=[tt.effort[list(tt.name).index(j)] for j in joint_names]
        condition=float(state['cond'].data)
        row=dict(t=t,phase=phase,condition=condition)
        for k,pi,ri,ei,fi in zip('xyz',p,r,e,force):
            row.update({f'p_{k}_m':pi,f'ref_{k}_m':ri,f'e_{k}_mm':ei,f'force_{k}_N':fi})
        for i,(qi,vi,ti) in enumerate(zip(q,dq,tau),1): row.update({f'q{i}_rad':qi,f'dq{i}_rad_s':vi,f'tau{i}_Nm':ti})
        if not all(math.isfinite(float(v)) for k,v in row.items() if k!='phase'): raise RuntimeError('Nonfinite feedback')
        # Optional transformed sensor feedback: not used by the controller,
        # and not treated as ground truth for force application.
        sensor=state.get('sensor')
        sensed=xyz(sensor.wrench.force) if (sensor is not None and sensor.header.frame_id=='world' and time.monotonic()-received['sensor']<5) else [math.nan]*3
        for k,v in zip('xyz',sensed): row[f'sensor_{k}_N']=float(v)
        rows.append(row); last_sample=t
        if condition>a.condition_limit: raise RuntimeError(f'Condition guard exceeded: {condition}')
        guard=a.motion_guard_mm if active=='D' else a.stationary_guard_mm
        if np.linalg.norm(e)>guard: raise RuntimeError(f'Cartesian error guard exceeded: {np.linalg.norm(e):.2f} mm')
        if active!='D' and np.linalg.norm(p-home)*1000>a.stationary_guard_mm: raise RuntimeError('Stationary displacement guard exceeded')
    def spin():
        if not rclpy.ok(): raise KeyboardInterrupt
        rclpy.spin_once(n,timeout_sec=.002)
        sample()
        if time.monotonic()-clock_wall[0]>10: raise RuntimeError('/clock stopped for >10 wall seconds')
    def wait_sim(duration):
        end=clock[0]+duration; old=clock[0]
        wall=time.monotonic()+max(30.,duration*100.)
        while clock[0]<end:
            spin()
            if clock[0]<old: raise RuntimeError('Simulation clock reset')
            old=clock[0]
            if time.monotonic()>wall: raise RuntimeError('Simulation phase wall timeout')
    def publish_gz(cmd):
        # Continue processing feedback during the CLI discovery / publish delay.
        with subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True) as proc:
            deadline=time.monotonic()+15
            try:
                while proc.poll() is None:
                    spin()
                    if time.monotonic()>deadline: raise RuntimeError('gz publish timed out')
                out,err=proc.communicate()
                if proc.returncode or re.search(r'error|failed',out+' '+err,re.I): raise RuntimeError(f'gz publish: {out} {err}')
            except BaseException:
                if proc.poll() is None: proc.kill(); proc.wait()
                raise
    def stamp(): return clock[0]-start_time
    def force_on(f):
        nonlocal pending_clear,phase,force
        phase='apply_pending'; events['on_request']=stamp(); pending_clear=True
        msg=(f'entity: {{id: {entity}, type: LINK}}, wrench: {{force: {{x: {f[0]}, y: {f[1]}, z: {f[2]}}}, torque: {{x: 0, y: 0, z: 0}}}}')
        publish_gz(['gz','topic','-t',base+'/persistent','-m','gz.msgs.EntityWrench','-p',msg])
        events['on']=stamp(); force=np.array(f); phase='loaded'
        if active=='D' and np.linalg.norm(xyz(state['e'].vector))<=.001:
            print('WARNING: already within 1 mm at force-on command completion; check motion overlap.',flush=True)
    def force_off():
        nonlocal pending_clear,phase,force
        phase='clear_pending'; events['off_request']=stamp(); publish_gz(clear_args)
        events['off']=stamp(); pending_clear=False; force=np.zeros(3); phase='recovery'
    try:
        client=AsyncParameterClient(n,ns)
        if not client.wait_for_services(timeout_sec=10): raise RuntimeError('Controller parameter services not ready')
        names=['impedance_mass_position','impedance_damping_position','impedance_stiffness_position','lambda_position','k1_position','k2_position','tanh_kappa','use_external_wrench','desired_wrench_position']
        future=client.get_parameters(names)
        rclpy.spin_until_future_complete(n,future,timeout_sec=10.)
        if not future.done() or future.result() is None: raise RuntimeError('Cannot read controller parameters')
        params=dict(zip(names,[parameter_value_to_python(v) for v in future.result().values]))
        params={k:(np.asarray(v).tolist() if v is not None else None) for k,v in params.items()}
        expected=[[2.5]*3,[120.]*3,[1600.]*3,[15.]*3,[0. if a.controller=='RIC-D' else 20.]*3,[0. if a.controller=='RIC-D' else 5.]*3,20.,False,[0.]*3]
        for k,v in zip(names,expected):
            if params[k] is None or not np.array_equal(params[k],v): raise RuntimeError(f'{k}: expected {v}, got {params[k]}')
        deadline=time.monotonic()+30
        while clock[0] is None or not all(k in state for k in ('p','ref','e','tau','joint','cond')) or pub.get_subscription_count()==0:
            rclpy.spin_once(n,timeout_sec=.1)
            if time.monotonic()>deadline: raise RuntimeError(f'Missing required feedback or command subscriber: {list(state)}')
        joint_names=list(state['tau'].name)
        if len(joint_names)!=3 or len(set(joint_names))!=3: raise RuntimeError(f'Expected three named commanded joints: {joint_names}')
        if state['p'].header.frame_id!='world' or state['ref'].header.frame_id!='world': raise RuntimeError('Expected world-frame poses')
        # Preserve the controller's existing hold reference; do not capture a new one.
        target=copy.deepcopy(state['ref']); home=xyz(target.pose.position)
        if np.linalg.norm(xyz(state['p'].pose.position)-home)>0.001: raise RuntimeError('Start from settled home reference (<1 mm error)')
        metadata={'controller':a.controller,'parameters':params,'world':a.world,'model':a.model,'link':a.link,'entity_id':entity,'joint_names':joint_names,'initial_reference_m':home.tolist(),'timing':{k:getattr(a,k) for k in ('baseline','load','recovery','motion_delay','sample_hz')},'effort_limits_Nm':a.effort_limits,'case_forces_N':{c:list(CASES[c]) for c in a.cases},'stationary_guard_mm':a.stationary_guard_mm,'motion_guard_mm':a.motion_guard_mm,'note':'Force times are CLI command completion estimates, not physics acknowledgements; asynchronous feedback sampled by receipt.'}
        (directory/'metadata.json').write_text(json.dumps(metadata,indent=2))
        print(f'{a.controller}: {a.model}::{a.link} entity {entity}, joints {joint_names}',flush=True)
        # Remove stale persistent contributions on this link before starting.
        publish_gz(clear_args); wait_sim(.5)
        for case in a.cases:
            if np.linalg.norm(xyz(state['p'].pose.position)-home)>a.recovery_mm/1000: raise RuntimeError('TCP has not recovered to home; increase --recovery or respawn')
            active=case; rows=[]; events={}; start_time=clock[0]; last_sample=None; phase='baseline'; force=np.zeros(3)
            print(f'U4-{case}: baseline; force {CASES[case]} N',flush=True)
            try:
                wait_sim(a.baseline)
                if case=='D':
                    # No other Cartesian reference node should be active.
                    cmd=copy.deepcopy(target); cmd.pose.position.x+=float(DELTA[0]); cmd.pose.position.y+=float(DELTA[1]); cmd.pose.position.z+=float(DELTA[2]);
                    sec=int(clock[0]); cmd.header.stamp.sec=sec; cmd.header.stamp.nanosec=int((clock[0]-sec)*1e9)
                    events['motion_request']=stamp(); pub.publish(cmd); phase='motion'
                    desired=home+DELTA; deadline=clock[0]+.5; wall=time.monotonic()+15
                    while np.linalg.norm(xyz(state['ref'].pose.position)-desired)>1e-5:
                        spin()
                        if clock[0]>deadline or time.monotonic()>wall: raise RuntimeError('50 mm reference not accepted')
                    events['motion']=stamp(); wait_sim(a.motion_delay)
                force_on(CASES[case]); print(f'U4-{case}: force command sent',flush=True)
                wait_sim(a.load); force_off(); print(f'U4-{case}: clear command sent',flush=True)
                wait_sim(a.recovery)
                result=write_case(directory,case,rows,events,a,'completed')
                print(json.dumps(result['metrics'],indent=2),flush=True)
            except BaseException as exc:
                # Clear first, save afterwards. An interrupt may have landed during publish.
                if pending_clear:
                    events['abort_clear_request']=stamp()
                    try:
                        cli(*clear_args); pending_clear=False
                        events['abort_clear_cli_ok']=True
                    except Exception as clear_exc:
                        events['abort_clear_cli_ok']=False
                        print(f'CLEAR FAILED: {clear_exc}; run: {clear_args}',flush=True)
                write_case(directory,case,rows,events,a,'aborted',str(exc))
                print(f'Partial data saved in {directory}',flush=True)
                raise
            finally: active=None
        print(f'Results saved in {directory}',flush=True)
    except BaseException:
        # Plot only after the finally block has made its last cleanup attempt.
        raise
    finally:
        # Best effort cleanup even if rclpy shut down on Ctrl+C.
        try: cli(*clear_args)
        except Exception as exc: print(f'FINAL CLEAR FAILED: {exc}\nManually run: {clear_args}',flush=True)
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def plot_runs(dirs,out,show=False):
    import matplotlib
    if not show: matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out.mkdir(parents=True,exist_ok=True)
    summary=[]
    for case in CASES:
        runs=[]
        for d in dirs:
            path=d/f'U4-{case}.csv'; js=d/f'U4-{case}.json'
            if not (path.exists() and js.exists()): continue
            info=json.loads(js.read_text()); ev=info['events_s']
            data=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8'))
            if not len(data): continue
            meta=json.loads((d/'metadata.json').read_text()) if (d/'metadata.json').exists() else {}
            # Never infer the historical force from today's CASES defaults.
            f=info.get('force_N',info.get('metrics',{}).get('force_N',meta.get('case_forces_N',{}).get(case)))
            if f is None:
                force_data=np.column_stack([data[f'force_{k}_N'] for k in 'xyz'])
                j=int(np.argmax(np.linalg.norm(force_data,axis=1)))
                f=force_data[j].tolist()
            f=np.asarray(f,dtype=float)
            u=f/np.linalg.norm(f) if np.linalg.norm(f)>0 else np.full(3,np.nan)
            label=f"{meta.get('controller',d.name)} | {f.tolist()} N | {info['status']}"
            anchor=ev.get('on',ev.get('on_request',0.))
            runs.append((label,data,ev,f,u,anchor,info))
            summary.append({'controller':meta.get('controller',d.name),'case':case,'status':info['status'],'reason':info.get('reason'),**info['metrics']})
        if not runs: continue
        if len(runs)>1 and any(not np.array_equal(r[3],runs[0][3]) for r in runs[1:]):
            print(f'WARNING U4-{case}: different force vectors; not a controlled comparison')
        fig,axes=plt.subplots(4,1,figsize=(11,12),sharex=True,constrained_layout=True)
        fig2,aa=plt.subplots(3,1,figsize=(11,9),sharex=True,constrained_layout=True)
        fig3,ff=plt.subplots(3,1,figsize=(11,9),sharex=True,constrained_layout=True)
        for label,data,ev,f,u,anchor,info in runs:
            t=data['t']-anchor; e=np.column_stack([data[f'e_{k}_mm'] for k in 'xyz'])
            en=np.linalg.norm(e,axis=1)
            axes[0].plot(t,en,label=label)
            axes[1].plot(t,e@u,label=label)
            for i in range(1,4):
                axes[2].plot(t,data[f'tau{i}_Nm'],label=f'{label} J{i}')
                axes[3].plot(t,data[f'dq{i}_rad_s'],label=f'{label} J{i}')
            aa[0].plot(t,data['condition'],label=label)
            pos=np.column_stack([data[f'p_{k}_m'] for k in 'xyz'])
            be=ev.get('motion_request',ev.get('on_request',anchor))
            mask=(data['t']>=max(0.,be-.5))&(data['t']<be)
            p0=pos[mask].mean(axis=0) if mask.any() else pos[0]
            aa[1].plot(t,(pos-p0)@u*1000,label=label)
            force=np.column_stack([data[f'force_{k}_N'] for k in 'xyz'])
            aa[2].step(t,force@u,where='post',label=f'{label} command')
            ff[0].plot(t,en,label=label)
            for j,k in enumerate('xyz'):
                ff[1].plot(t,e[:,j],label=f'{label} e{k}')
                ff[2].step(t,force[:,j],where='post',label=f'{label} F{k} command')
            if all(f'sensor_{k}_N' in data.dtype.names for k in 'xyz'):
                sensor=np.column_stack([data[f'sensor_{k}_N'] for k in 'xyz'])
                if np.isfinite(sensor).any():
                    aa[2].plot(t,sensor@u,alpha=.7,label=f'{label} sensor (unverified)')
                    for j,k in enumerate('xyz'):
                        if np.isfinite(sensor[:,j]).any(): ff[2].plot(t,sensor[:,j],linestyle=':',alpha=.7,label=f'{label} F{k} sensor')
            for ax in [*axes,*aa,*ff]:
                if 'on_request' in ev: ax.axvspan(ev['on_request']-anchor,ev.get('on',data['t'][-1])-anchor,color='gray',alpha=.10)
                if 'on' in ev: ax.axvline(0,linestyle='--',color='k',alpha=.45)
                if 'off' in ev: ax.axvline(ev['off']-anchor,linestyle=':',color='k',alpha=.55)
                if 'motion' in ev: ax.axvline(ev['motion']-anchor,linestyle='-.',alpha=.4)
                if info['status']!='completed': ax.axvline(t[-1],linestyle=':',color='red',alpha=.6)
        for figx,axs,labels,suffix,title in [
            (fig,axes,['TCP error norm [mm]','Signed error along force [mm]','Commanded torque [Nm]','Joint velocity [rad/s]'],'response','Tracking and joint response'),
            (fig2,aa,['Jacobian condition','Displacement along force [mm]','Force along test axis [N]'],'diagnostics','Conditioning, displacement and force'),
            (fig3,ff,['TCP tracking error norm [mm]','Signed TCP error [mm]','TCP force [N]'],'error_force','Tracking error and applied TCP force')]:
            for ax,yl in zip(axs,labels):
                ax.set_ylabel(yl); ax.grid(alpha=.25); ax.legend(loc='best',fontsize=7)
            axs[-1].set_xlabel('Simulation time relative to force-on estimate (request if incomplete) [s]')
            figx.suptitle(f'U4-{case}: {title}\nShading: CLI apply window; red dotted: aborted sample; force command is not measured force')
            figx.savefig(out/f'U4-{case}_{suffix}.png',dpi=150)
            if not show: plt.close(figx)
    if summary:
        keys=list(dict.fromkeys(k for row in summary for k in row))
        with (out/'summary.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(summary)
    if show: plt.show()
    if not summary: print('No recorded cases to plot')


if __name__=='__main__':
    a=arguments()
    try:
        if a.compare: plot_runs(a.compare,a.out/'comparison',a.show)
        elif a.plot_only: plot_runs([a.plot_only],a.plot_only,a.show)
        else:
            directory=a.out/a.controller
            try:
                run(a)
            except BaseException:
                if directory.exists():
                    try: plot_runs([directory],directory,a.show)
                    except Exception as exc: print(f'Partial plotting failed: {exc}')
                raise
            else: plot_runs([directory],directory,a.show)
    except KeyboardInterrupt:
        print('Interrupted. Verify external wrench is cleared; stop simulation if uncertain.')
        raise SystemExit(130)
    except Exception as exc:
        print(f'ERROR: {exc}')
        raise SystemExit(1)
