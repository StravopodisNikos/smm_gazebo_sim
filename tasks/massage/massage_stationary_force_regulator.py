#!/usr/bin/env python3
"""M08: stationary 5 N normal-force regulation in Gazebo with RIC-R6.

Default: preflight only. --execute moves. --offline-only uses no ROS.
Dependencies: existing massage_trajectory_executor_v2.py and M04 modules.
Outer-loop normal displacement control; no wrench injection or massage stroke.
Sampled guards are not an emergency stop; on abort pause/stop Gazebo.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import massage_trajectory_executor_v2 as m06
from massage_approach_plan import Screen, read_world, rows_csv

require = m06.require
# Fixed conservative experimental settings for this simulation benchmark.
HZ = 50.
NEAR = .003                 # m: baseline before contact
SEARCH_LOWEST = -.0015      # m: original M07 contact search floor
LOWEST = -.00265             # m: screened virtual reference floor for regulation
STEP = .00025              # m: contact search step
MAX_MEASURED_INWARD = .003  # m: supporting-plane gap floor
LATERAL_LIMIT = .003        # m: sphere center line tracking bound
CONTACT_N = 1.0             # positive normal force change above local baseline
FORCE_LIMIT = 7.0           # N: both absolute and baseline-corrected force magnitude
NORMAL_FORCE_LIMIT = 6.5    # N: corrected normal force hard guard
SEARCH_FORCE_LIMIT = 5.0    # N: original M07 hard force guard before regulation
TARGET_N = 5.0
FORCE_TOL_N = .25
RAMP_RATE_N_S = .5
FORCE_GAIN_M_NS = .00025
FORCE_FILTER_S = .10
MAX_HDOT = .0004
REGULATION_TIMEOUT_S = 35.
HOLD_S = 5.
RETRACT_S = 6.
TORQUE_LIMIT_NM = np.array([80., 55., 55.])
EARLY_FORCE_LIMIT = 1.0     # N before baseline, including free-space approach
CONTACT_NEAR_M = .001      # contact signature requires measured gap <= 1 mm
CONFIRM_S = .25             # simulation seconds with positive normal force
BASELINE_S = 1.0
BASELINE_STD_N = .15
RELEASE_N = .5
APPROACH_S = 20.
DESCENT_S = 8.
STEP_S = .6
STEP_HOLD_S = .4


def smooth(u):
    u = float(np.clip(u, 0., 1.))
    return u**3*(10.+u*(-15.+6.*u))


class NormalRegulator:
    """Rate-limited integral displacement regulator, updated on distinct force stamps.

    h decreases into the target; Fn is the positive environment-on-tool force.
    Saturate h itself (no hidden accumulated integral when at a bound).
    """
    def __init__(self, h, fn, stamp, now):
        self.h = float(h)
        self.filtered = float(fn)
        self.initial_target = float(np.clip(fn, CONTACT_N, TARGET_N))
        self.start = now
        self.last_stamp = stamp
        self.target = self.initial_target
        self.velocity = 0.
        self.good_since = None
        self.good_stamps = set()
        self.floor_since = None
        self.loss_since = None
        self.done = False
        self.stop_reason = None

    def update(self, fn, stamp, now):
        require(np.isfinite([fn, stamp, now]).all(), 'Nonfinite regulator input')
        self.target = min(TARGET_N, self.initial_target+RAMP_RATE_N_S*(now-self.start))
        self.velocity = 0.
        require(stamp >= self.last_stamp-1e-9, 'Force stamp moved backwards')
        if stamp <= self.last_stamp+1e-9:
            return self.h       # Do not integrate duplicated feedback
        dt = stamp-self.last_stamp
        require(dt <= .10+1e-9, 'Force sample interval exceeded 100 ms')
        self.last_stamp = stamp
        self.filtered += -np.expm1(-dt/FORCE_FILTER_S)*(fn-self.filtered)
        rate = float(np.clip(FORCE_GAIN_M_NS*(self.filtered-self.target), -MAX_HDOT, MAX_HDOT))
        old = self.h
        self.h = float(np.clip(old+rate*dt, LOWEST, NEAR))
        self.velocity = (self.h-old)/dt

        # On a normal convergence failure, stop advancing and use screened release.
        if self.h <= LOWEST+1e-9 and self.target-self.filtered > FORCE_TOL_N:
            if self.floor_since is None:self.floor_since = now
            if now-self.floor_since >= 1.:
                self.stop_reason = 'Reference floor reached with insufficient force'
        else:self.floor_since = None
        if fn < .3:
            if self.loss_since is None:self.loss_since = now
            if now-self.loss_since >= 1.:
                self.stop_reason = 'Sustained contact lost'
        else:self.loss_since = None

        # Both filtered and unfiltered force must remain within the band.
        if self.target >= TARGET_N-1e-9 and abs(fn-TARGET_N)<=FORCE_TOL_N and abs(self.filtered-TARGET_N)<=FORCE_TOL_N:
            if self.good_since is None:self.good_since = now
            self.good_stamps.add(stamp)
            if now-self.good_since>=HOLD_S and len(self.good_stamps)>=int(HOLD_S*HZ*.8):
                self.done = True
        else:
            self.good_since = None
            self.good_stamps.clear()
        if now-self.start >= REGULATION_TIMEOUT_S and not self.done:
            self.stop_reason = '5 N regulation timed out'
        return self.h


def by_name(report, filename):
    paths = [Path(p) for p in report['input_sha256'] if Path(p).name == filename]
    require(len(paths) == 1, f'Missing/ambiguous screened {filename}')
    return paths[0]


def load(a):
    # Full M06 provenance/FK and path checks; retain the proven home branch.
    base = m06.load_plan(a)
    report, robot, screen, data, home, home_p, sign = base
    require(report['stages'].get('descent_geometry_only',{}).get('result')=='PASS',
            'M04 descent geometry has not passed')
    cp = json.loads(by_name(report,'contact_plan.json').read_text())
    geo = json.loads(by_name(report,'geometry.json').read_text())
    hover = float(cp['hover_clearance_m'])
    require(abs(hover-.020)<1e-8, 'This M08 test expects the screened 20 mm clearance')
    scene, planes = read_world(a.sdf)
    screen_off = Screen(robot,scene,planes,report['world_margin_m'],report['self_margin_m'])
    require(np.count_nonzero(screen.contact_pair)==1, 'Expected exactly one intentional tool contact pair')
    ell = [s for s in scene if s.name.startswith('human_back_target::back_surface:')]
    require(len(ell)==1 and ell[0].kind==1, 'Expected one ellipsoid collision')
    ell=ell[0]
    require(np.allclose(ell.dims,geo['radii_m'],atol=1e-10) and
            np.allclose(ell.T,geo['world_from_ellipsoid'],atol=1e-10), 'SDF collision differs from geometry')
    dpath=by_name(report,'descent.csv')
    _,qd,_,cd=rows_csv(dpath)
    raw=np.atleast_1d(np.genfromtxt(dpath,delimiter=',',names=True))
    P=np.column_stack([raw[f'surface_{k}_m'] for k in 'xyz'])
    N=np.column_stack([raw[f'normal_{k}'] for k in 'xyz'])
    p0=P[0]; n=N[0]
    require(np.isfinite(np.c_[P,N]).all() and np.allclose(P,p0,atol=1e-9) and
            np.allclose(N,n,atol=1e-9), 'Descent is not at one fixed surface point')
    local=ell.T[:3,:3].T@(p0-ell.T[:3,3])
    expected=ell.T[:3,:3]@(local/ell.dims**2); expected/=np.linalg.norm(expected)
    require(abs(np.sum((local/ell.dims)**2)-1)<1e-7 and np.linalg.norm(n-expected)<1e-7,
            'Surface point/normal inconsistent with ellipsoid collision')
    require(np.linalg.norm(qd[0]-data['approach']['q'][-1])<1e-7, 'Hover/descent branch discontinuity')
    require(np.linalg.norm(cd[-1]-(p0+robot.radius*n))<1e-6,'Descent endpoint is not tangency')
    # Plan a continuation of the first surface normal with independent URDF FK.
    # At h=0 the sphere is tangent; negative h is a virtual reference offset.
    # Exempt only the one intentional pair; all other margins remain M04 margins.
    hs=np.linspace(hover,LOWEST,int(np.ceil((hover-LOWEST)/.00005))+1)
    qs=[]; q=qd[0].copy()
    min_world=float('inf'); min_self=float('inf'); min_margin=float('inf'); max_k=0.; max_res=0.
    def checked(q,h):
        nonlocal min_world,min_self,min_margin,max_k,max_res
        W,p,c,J,Jc=robot.fk(q)
        goal=p0+(robot.radius+h)*n
        residual=np.linalg.norm(c-goal)
        margin=float(np.min(np.minimum(q-robot.lo,robot.hi-q)))
        k=max(np.linalg.cond(J),np.linalg.cond(Jc))
        world,selfgap,fail=screen_off.evaluate(W,allow_tool_contact=True)
        require(residual<=1e-6 and np.linalg.det(J)*sign>0 and k<=100 and margin>=.05 and not fail,
                f'M08 normal path failed at h={1000*h:.3f} mm: {fail[:1]}, residual={residual:.3g}')
        min_world=min(min_world,world);min_self=min(min_self,selfgap)
        min_margin=min(min_margin,margin);max_k=max(max_k,k);max_res=max(max_res,residual)
    for i,h in enumerate(hs):
        goal=p0+(robot.radius+h)*n
        if i:
            fit=least_squares(lambda x:robot.fk(x)[2]-goal,q,
                jac=lambda x:robot.fk(x)[4],bounds=(robot.lo+.05,robot.hi-.05),
                xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=100)
            require(fit.success, f'Normal IK failed at h={1000*h:.3f} mm')
            q=fit.x
        checked(q,h);qs.append(q.copy())
    qs=np.asarray(qs)
    for i in range(len(hs)-1):
        checked((qs[i]+qs[i+1])/2,(hs[i]+hs[i+1])/2)
    # Check speed of linearly interpolated joint references on every interval.
    slope=np.max(abs(np.diff(qs,axis=0)/np.diff(hs)[:,None]),axis=0)
    max_hdot=max(MAX_HDOT,1.875*max((hover-NEAR)/DESCENT_S, STEP/STEP_S, (NEAR-LOWEST)/RETRACT_S))
    speed=slope*max_hdot
    require(np.all(speed<=np.minimum(robot.vmax,.25)), 'Normal-stage velocity bound failed')
    # Original approach is 20 s; return retraces exactly the same path.
    ap=data['approach']; apspeed=np.max(abs(np.diff(ap['q'],axis=0)/np.diff(ap['t'])[:,None]),axis=0)*ap['t'][-1]/APPROACH_S
    require(np.all(apspeed<=np.minimum(robot.vmax,.25)), 'Approach speed failed')
    info=dict(surface_point_m=p0.tolist(),outward_normal=n.tolist(),sphere_radius_m=robot.radius,
              hover_gap_m=hover,search_floor_m=SEARCH_LOWEST,regulation_reference_floor_m=LOWEST,normal_ik_samples=len(hs),
              max_center_residual_mm=1000*max_res,min_other_world_sep_bound_m=min_world,
              min_self_sep_bound_m=min_self,min_joint_margin_rad=min_margin,max_condition=max_k,
              peak_normal_reference_joint_speed_bound_rad_s=speed.tolist(),
              peak_approach_reference_joint_speed_rad_s=apspeed.tolist(),
              approach_screening_sha256=ap['sha256'],descent_input_sha256=m06.digest(dpath))
    print('M08 NORMAL PATH OFFLINE PASS:',json.dumps(info,indent=2),flush=True)
    return base,(p0,n,hs,qs,info)


def plot(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8'))
    fig,ax=plt.subplots(6,1,figsize=(11,14),sharex=True)
    t=d['elapsed_sim_s']
    ax[0].plot(t,d['center_gap_mm'],label='Measured plane gap');ax[0].plot(t,d['reference_gap_mm'],'--',label='Reference gap')
    ax[0].axhline(0,color='k',ls=':',label='Geometric tangency')
    ax[0].axhline(1000*LOWEST,color='tab:red',ls=':',label='Reference floor')
    ax[0].set_ylabel('Gap [mm]')
    ax[1].plot(t,d['normal_force_N'],label='Raw normal force');ax[1].plot(t,d['delta_normal_N'],label='Baseline-corrected normal force')
    ax[1].plot(t,d['desired_normal_N'],'--',label='Force reference')
    ax[1].plot(t,d['filtered_normal_N'],alpha=.8,label='Filtered force')
    ax[1].axhline(TARGET_N,color='k',ls=':',label='5 N target')
    ax[1].axhline(NORMAL_FORCE_LIMIT,color='tab:red',ls=':',label='Normal force guard')
    ax[1].set_ylabel('Normal force [N]')
    ax[2].plot(t,d['force_error_N'],label='Reference - corrected force')
    ax[2].axhspan(-FORCE_TOL_N,FORCE_TOL_N,color='green',alpha=.12,label='Hold tolerance')
    ax[2].set_ylabel('Force error [N]')
    for k in 'xyz':ax[3].plot(t,d[f'force_{k}_N'],label=f'F{k}')
    ax[3].set_ylabel('World force [N]')
    ax[4].plot(t,d['error_mm'],label='TCP error');ax[4].set_ylabel('Error [mm]')
    for j in range(1,4):ax[5].plot(t,d[f'tau{j}_Nm'],label=f'J{j}')
    ax[5].set_ylabel('Command torque [Nm]');ax[5].set_xlabel('Simulation time [s]')
    for a in ax:a.grid(alpha=.3);a.legend(fontsize=8,loc='best')
    # Mark stage boundaries without stacking unreadable text for each search step.
    stage=d['stage'];idx=np.flatnonzero(stage[1:]!=stage[:-1])+1
    for a in ax:
        for i in idx:a.axvline(t[i],color='gray',alpha=.15,linewidth=.7)
    fig.tight_layout();fig.savefig(path.with_name('m08_stationary_force.png'),dpi=160);plt.close(fig)


def run(a,plan):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from geometry_msgs.msg import PoseStamped,WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from rosgraph_msgs.msg import Clock
    from controller_manager_msgs.srv import ListControllers

    base,normal=plan
    report,robot,screen,data,home,home_p,sign=base
    p0,n,hs,qs,info=normal
    joints={j.attrib['name']:j for j in ET.parse(a.urdf).getroot().findall('joint')}
    ratings=np.array([float(joints[name].find('limit').attrib['effort']) for name in robot.names])
    require(np.isfinite(ratings).all() and np.all(ratings>0),'Invalid URDF effort limits')
    torque_limit=np.minimum(TORQUE_LIMIT_NM,ratings)
    ns='/smm_cartesian_controller';command=ns+'/desired_cartesian_state';names=robot.names
    a.out.mkdir(parents=True,exist_ok=True)
    summary=a.out/'m08_summary.json'; csvpath=a.out/'m08_tracking.csv'
    require(not summary.exists() and not csvpath.exists(),'Choose a fresh --out directory')
    rclpy.init(args=[]);node=Node('massage_stationary_force_regulator')
    states={};received={};sim=[None];last_clock_wall=[time.monotonic()];clock_error=[False]
    pub=None;sent=False;rows=[];logfile=None;writer=None;baseline=None;start=None
    regulation_enabled=False;regulation_pass=False;regulation_reason=None
    result='ABORT';reason='Not completed';last_tick=None;last_q=None;last_h=None;event=None
    metadata=dict(result='RUNNING',execute=a.execute,offline_plan=info,
                  planned_urdf_sha256=m06.digest(a.urdf),sdf_sha256=m06.digest(a.sdf),
                  approach_plan_sha256=m06.digest(a.plan_dir/'approach_plan.json'),
                  force_regulator=dict(target_N=TARGET_N,tolerance_N=FORCE_TOL_N,hold_s=HOLD_S,
                                     ramp_rate_N_s=RAMP_RATE_N_S,gain_m_per_N_s=FORCE_GAIN_M_NS,
                                     filter_time_constant_s=FORCE_FILTER_S,max_normal_speed_m_s=MAX_HDOT,
                                     reference_floor_m=LOWEST,timeout_s=REGULATION_TIMEOUT_S),
                  guards=dict(force_N=FORCE_LIMIT,normal_force_N=NORMAL_FORCE_LIMIT,
                              search_force_N=SEARCH_FORCE_LIMIT,torque_limit_Nm=torque_limit.tolist(),
                              normal_contact_N=CONTACT_N,contact_confirm_s=CONFIRM_S,
                              center_plane_gap_floor_m=-MAX_MEASURED_INWARD,lateral_error_m=LATERAL_LIMIT,
                              world_margin_m=a.world_guard_m,self_margin_m=a.self_guard_m,
                              TCP_error_mm=a.error_guard_mm,joint_error_rad=a.joint_guard_rad,
                              condition_limit=a.condition_limit))
    summary.write_text(json.dumps(metadata,indent=2)+'\n')

    def clock_cb(msg):
        now=msg.clock.sec+1e-9*msg.clock.nanosec
        if sim[0] is not None and now<sim[0]-1e-8:clock_error[0]=True
        if now!=sim[0]:last_clock_wall[0]=time.monotonic()
        sim[0]=now;states['clock']=msg

    def cb(key):
        def receive(msg):
            states[key]=msg;received[key]=(time.monotonic(),sim[0])
        return receive
    subs=[node.create_subscription(Clock,'/clock',clock_cb,qos_profile_sensor_data)]
    for key,typ,topic in [('p',PoseStamped,ns+'/current_cartesian_state'),('joint',JointState,'/joint_states'),
                          ('condition',Float64,ns+'/jacobian_condition'),('tau',JointState,ns+'/commanded_torque'),
                          ('force',WrenchStamped,ns+'/external_wrench')]:
        subs.append(node.create_subscription(typ,topic,cb(key),qos_profile_sensor_data))

    def spin():
        require(rclpy.ok(),'ROS shutdown');rclpy.spin_once(node,timeout_sec=.005)
        require(not clock_error[0],'Simulation clock reset')
        require(time.monotonic()-last_clock_wall[0]<a.wall_stall_s,'/clock stopped')

    def await_future(fut,label):
        deadline=time.monotonic()+30.
        while not fut.done():
            require(time.monotonic()<deadline,f'Service timed out: {label}');spin()
        require(fut.result() is not None,f'Service failed: {label}')
        return fut.result()

    def params(name,keys):
        client=AsyncParameterClient(node,name)
        require(client.wait_for_services(timeout_sec=15),f'Parameters unavailable: {name}')
        res=await_future(client.get_parameters(keys),name)
        require(len(res.values)==len(keys),'Incomplete parameter response')
        out={k:parameter_value_to_python(v) for k,v in zip(keys,res.values)}
        return {k:list(v) if not isinstance(v,(str,bytes,bool)) and hasattr(v,'__iter__') else v for k,v in out.items()}

    def fresh(key):
        if key not in received or sim[0] is None:return False
        wall,rx=received[key]
        return rx is not None and -1e-8<=sim[0]-rx<=a.feedback_timeout_s and time.monotonic()-wall<=a.wall_stall_s

    def geometry(q):
        W,p,c,J,Jc=robot.fk(q)
        v=c-p0-robot.radius*n; g=float(n@v); lateral=float(np.linalg.norm(v-g*n))
        return W,p,J,Jc,g,lateral

    def snapshot(contact=False,free_force=True):
        require(all(fresh(k) for k in ('p','joint','condition','tau','force')),'Missing/stale telemetry')
        for k in ('p','force'):require(states[k].header.frame_id=='world',f'Unexpected {k} frame')
        for k in ('p','joint','force','tau'):
            stamp=states[k].header.stamp;s=stamp.sec+stamp.nanosec*1e-9;age=sim[0]-s
            if k=='tau' and not (-.05<=age<=a.feedback_timeout_s):
                require(-.05<=time.time()-s<=2.,'Invalid/stale torque wall stamp')
            else:require(-.05<=age<=(.10 if k=='force' else a.feedback_timeout_s),f'Invalid/stale {k} stamp: {age:.3f}s')
        p=m06.xyz(states['p'].pose.position);q=m06.ordered(states['joint'],names,'position')
        dq=m06.ordered(states['joint'],names,'velocity');tau=m06.ordered(states['tau'],names,'effort')
        F=m06.xyz(states['force'].wrench.force);cond=float(states['condition'].data)
        require(np.isfinite(cond) and 1<=cond<=a.condition_limit,f'Jacobian condition {cond}')
        require(np.all(q>robot.lo+.05) and np.all(q<robot.hi-.05),'Joint margin <0.05 rad')
        require(np.all(abs(dq)<=np.minimum(robot.vmax,.25)),'Joint velocity guard')
        require(np.isfinite(tau).all() and np.all(abs(tau)<torque_limit),
                f'Command torque reached guard: {tau.tolist()} Nm')
        W,pfk,J,Jc,g,lateral=geometry(q);kc=max(np.linalg.cond(J),np.linalg.cond(Jc))
        require(np.linalg.det(J)*sign>0 and kc<=a.condition_limit,'Branch/URDF condition guard')
        require(np.linalg.norm(p-pfk)<=.002,'Measured TCP vs URDF FK mismatch')
        world,selfgap,fail=screen.evaluate(W,allow_tool_contact=contact)
        require(not fail,f'Non-contact geometry guard: {fail[:1]}')
        if contact:
            require(g>=-MAX_MEASURED_INWARD and lateral<=LATERAL_LIMIT,
                    f'Contact geometry guard: gap={1000*g:.3f} mm, lateral={1000*lateral:.3f} mm')
        return dict(p=p,q=q,dq=dq,tau=tau,F=F,cond=cond,g=g,lateral=lateral,world=world,selfgap=selfgap,
                    free_force=free_force,force_stamp=states['force'].header.stamp.sec+1e-9*states['force'].header.stamp.nanosec)

    def force_guards(s):
        F=s['F'];mag=np.linalg.norm(F)
        limit=FORCE_LIMIT if regulation_enabled else SEARCH_FORCE_LIMIT
        require(mag<=limit,f'Absolute force guard: {mag:.3f} N')
        if s['free_force']:require(mag<=EARLY_FORCE_LIMIT,f'Unexpected precontact force: {mag:.3f} N')
        if baseline is not None and not s['free_force']:
            dF=F-baseline;fn=float(n@dF)
            require(np.linalg.norm(dF)<=limit,'Baseline-corrected force magnitude guard')
            require(fn<=NORMAL_FORCE_LIMIT,f'Normal force overshoot guard: {fn:.3f} N')
            require(fn>-CONTACT_N,f'Unexpected inward normal force {fn:.3f} N; check sensor sign')
            require(np.linalg.norm(dF-fn*n)<=1.5,'Tangential force guard (1.5 N)')

    def next_tick():
        nonlocal last_tick
        if last_tick is None:last_tick=sim[0]-1/HZ
        while sim[0]-last_tick<1/HZ-1e-8:spin()
        require(sim[0]-last_tick<=.10,'Simulation command loop missed timing budget')
        last_tick=sim[0];return last_tick

    def q_at(h):
        require(LOWEST-1e-10<=h<=info['hover_gap_m']+1e-10,'Reference normal offset out of range')
        return np.array([np.interp(h,hs[::-1],qs[::-1,i]) for i in range(3)])

    def publish(q,h):
        nonlocal sent,last_q,last_h
        W,p,_,_,_=robot.fk(q);quat=Rotation.from_matrix(W['tcp'][:3,:3]).as_quat()
        msg=PoseStamped();msg.header.stamp=states['clock'].clock;msg.header.frame_id='world'
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,p)
        msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=map(float,quat)
        require(pub.get_subscription_count()>0 and node.count_publishers(command)==1,'Reference publisher/subscriber mismatch')
        pub.publish(msg);last_q=q.copy();last_h=h;sent=True

    def tick(q,stage,h=None,contact=False,free_force=True,search=False,reg=None):
        # Observe and check the previous commanded sample before issuing another.
        s=snapshot(contact,free_force)
        if reg is not None:
            fn=float(n@(s['F']-baseline))
            h=reg.update(fn,s['force_stamp'],sim[0]);q=q_at(h)
            stage='force_hold' if reg.target>=TARGET_N-1e-9 else 'force_ramp'
        W,ref,J,Jc,refgap,_=geometry(q)
        row=dict(elapsed_sim_s=sim[0]-start,stage=stage,reference_gap_mm=1000*refgap,
                 center_gap_mm=1000*s['g'],lateral_mm=1000*s['lateral'],normal_force_N=float(n@s['F']),
                 delta_normal_N=float(n@(s['F']-baseline)) if baseline is not None else float('nan'),
                 desired_normal_N=reg.target if reg is not None else float('nan'),
                 filtered_normal_N=reg.filtered if reg is not None else float('nan'),
                 force_error_N=reg.target-float(n@(s['F']-baseline)) if reg is not None else float('nan'),
                 normal_reference_speed_mm_s=1000*reg.velocity if reg is not None else float('nan'),
                 force_sample_stamp_s=s['force_stamp'],
                 force_norm_N=float(np.linalg.norm(s['F'])),error_mm=float(np.linalg.norm(ref-s['p'])*1000),
                 joint_error_rad=float(np.max(abs(q-s['q']))),condition=s['cond'],
                 world_sep_bound_m=s['world'],self_sep_bound_m=s['selfgap'])
        for i,k in enumerate('xyz'):
            row.update({f'p_{k}_m':s['p'][i],f'ref_{k}_m':ref[i],f'force_{k}_N':s['F'][i],
                        f'q{i+1}_rad':s['q'][i],f'qref{i+1}_rad':q[i],f'dq{i+1}_rad_s':s['dq'][i],f'tau{i+1}_Nm':s['tau'][i]})
        nonlocal writer
        if writer is None:writer=csv.DictWriter(logfile,fieldnames=row.keys());writer.writeheader()
        writer.writerow(row);rows.append(row);logfile.flush()
        force_guards(s)
        require(row['error_mm']<=a.error_guard_mm and row['joint_error_rad']<=a.joint_guard_rad,
                f'{stage} tracking guard: {row["error_mm"]:.3f} mm, {row["joint_error_rad"]:.5f} rad')
        if reg is not None:
            require(row['delta_normal_N']<CONTACT_N or s['g']<=CONTACT_NEAR_M,'Contact-like force while too far from surface')
        if reg is not None and reg.stop_reason is not None:
            return s,False  # Keep last command; release from last_h below.
        if search and row['delta_normal_N']>=CONTACT_N:
            require(s['g']<=CONTACT_NEAR_M,'Contact-like force while too far from surface')
            return s,True  # Do not publish a deeper target on this tick.
        if search and s['g']>CONTACT_NEAR_M:
            require(np.linalg.norm(s['F']-baseline)<CONTACT_N,'Unexpected force before surface')
        publish(q,h)
        return s,False

    def settled(q,stage,h=None,contact=False,free_force=True,dwell=.5):
        begin=sim[0];good=None
        while True:
            next_tick();s,_=tick(q,stage,h,contact,free_force)
            _,ref,_,_,_,_=geometry(q)
            if np.linalg.norm(s['p']-ref)<=.001 and np.max(abs(s['q']-q))<=.005 and np.max(abs(s['dq']))<=.01:
                if good is None:good=sim[0]
                if sim[0]-good>=dwell:return s
            else:good=None
            require(sim[0]-begin<=10.,f'{stage}: endpoint failed to settle')

    def approach(reverse=False):
        d=data['approach'];stage='return_home' if reverse else 'approach';begin=sim[0];report_next=0.
        print(f'START {stage.upper()} ({APPROACH_S:.1f} sim s)',flush=True)
        while True:
            next_tick();elapsed=min(APPROACH_S,sim[0]-begin);u=elapsed/APPROACH_S
            q,_,_=m06.target(robot,d,(1-u if reverse else u)*d['t'][-1])
            tick(q,stage)
            if elapsed>=report_next:
                print(f'{stage} {elapsed:.1f}/{APPROACH_S:.1f}s: error={rows[-1]["error_mm"]:.3f} mm',flush=True);report_next+=2.
            if elapsed>=APPROACH_S:break
        settled(q,stage+'_settle')

    def normal_move(h0,h1,duration,stage,free_force=True,search=False):
        begin=sim[0]
        while True:
            next_tick();u=min(1.,(sim[0]-begin)/duration);h=h0+(h1-h0)*smooth(u)
            _,hit=tick(q_at(h),stage,h,True,free_force,search)
            if hit:return True
            if u>=1.:return False

    def hold(h,duration,stage,free_force=True,search=False):
        begin=sim[0];samples=[]
        while True:
            next_tick();s,hit=tick(q_at(h),stage,h,True,free_force,search);samples.append(s)
            if hit or sim[0]-begin>=duration:return samples,hit

    try:
        client=node.create_client(ListControllers,'/controller_manager/list_controllers')
        require(client.wait_for_service(timeout_sec=15),'Controller manager unavailable')
        cs=await_future(client.call_async(ListControllers.Request()),'list_controllers').controller
        require(any(c.name==ns[1:] and c.state=='active' and c.type=='smm_controllers/CartesianRobustImpedanceController' for c in cs),'Active RIC required')
        node.destroy_client(client)
        gains={'impedance_mass_position':2.5,'impedance_damping_position':120.,'impedance_stiffness_position':1600.,
               'lambda_position':15.,'k1_position':20.,'k2_position':5.,'desired_wrench_position':0.,'desired_wrench_orientation':0.}
        p=params(ns,['use_external_wrench',*gains]);metadata['controller_parameters']=p
        require(p['use_external_wrench'] is False,'Keep use_external_wrench=false: outer force loop changes only TCP position')
        for key,val in gains.items():
            v=np.asarray(p[key],float);require(v.shape==(3,) and np.allclose(v,val,atol=1e-9,rtol=0),f'Unexpected RIC-R6 {key}: {v}')
        xml=params('/robot_state_publisher',['robot_description'])['robot_description']
        m06.check_live_model(a.urdf,xml,names,home);(a.out/'live_robot.urdf').write_text(xml)
        metadata['live_urdf_sha256']=m06.digest(a.out/'live_robot.urdf')
        deadline=time.monotonic()+a.wall_startup_s
        while not all(fresh(k) for k in ('p','joint','condition','tau','force')):
            require(time.monotonic()<deadline,'Timed out waiting for pose/joint/torque/force telemetry');spin()
        require(node.count_publishers(command)==0,'Stop all Cartesian reference publishers')
        begin=sim[0]
        while sim[0]-begin<.5:
            next_tick();s=snapshot();force_guards(s)
            require(np.max(abs(s['q']-home))<=.001 and np.linalg.norm(s['p']-home_p)<=.001 and np.max(abs(s['dq']))<=.01,
                    'Robot not settled at M05 home; restart Gazebo')
        metadata['home_check']=dict(q_rad=s['q'].tolist(),tcp_m=s['p'].tolist(),force_N=s['F'].tolist())
        print('M08 LIVE PREFLIGHT PASS: RIC-R6, stable home, intended normal path screened',flush=True)
        if not a.execute:
            result='PREFLIGHT_PASS';reason='No commands published'
        else:
            pub=node.create_publisher(PoseStamped,command,10)
            deadline=time.monotonic()+30
            while pub.get_subscription_count()==0:
                require(time.monotonic()<deadline,'No controller reference subscriber');spin()
            logfile=csvpath.open('w',newline='');start=sim[0];last_tick=None
            approach();hover=info['hover_gap_m']
            print('START DESCENT to 3 mm precontact offset',flush=True)
            normal_move(hover,NEAR,DESCENT_S,'descent');settled(q_at(NEAR),'precontact_settle',NEAR,True)
            samples,_=hold(NEAR,BASELINE_S,'baseline')
            unique={item['force_stamp']:item['F'] for item in samples}
            require(len(unique)>=10,'Insufficient distinct force timestamps during baseline')
            F0=np.array(list(unique.values()));baseline=F0.mean(axis=0)
            require(np.max(np.std(F0,axis=0))<=BASELINE_STD_N and np.linalg.norm(baseline)<=EARLY_FORCE_LIMIT,
                    'Unstable or excessive precontact force baseline')
            metadata['baseline_force_world_N']=baseline.tolist()
            print(f'BASELINE {baseline.tolist()} N; START CONTACT SEARCH',flush=True)
            h=NEAR;hit=False
            while h>SEARCH_LOWEST+1e-10:
                hnew=max(SEARCH_LOWEST,h-STEP)
                hit=normal_move(h,hnew,STEP_S,'search',False,True)
                if not hit:_,hit=hold(hnew,STEP_HOLD_S,'search',False,True)
                if hit:break
                h=hnew
                print(f'h_ref={1000*h:.2f} mm; delta Fn={rows[-1]["delta_normal_N"]:.3f} N',flush=True)
            confirmed=False
            if hit:
                # Freeze EXACTLY the last published target; no deeper target is sent.
                h=last_h;frozen=last_q.copy();begin=sim[0];good=None;confirm_stamps=set()
                event=dict(detected_at_sim_s=float(sim[0]-start),frozen_reference_gap_mm=float(1000*h),
                           measured_gap_mm=rows[-1]['center_gap_mm'],delta_normal_N=rows[-1]['delta_normal_N'])
                print('CONTACT CANDIDATE:',event,flush=True)
                while sim[0]-begin<.7:
                    next_tick();s,_=tick(frozen,'contact_confirm',h,True,False)
                    if n@(s['F']-baseline)>=CONTACT_N and s['g']<=CONTACT_NEAR_M:
                        if good is None:good=sim[0]
                        confirm_stamps.add(s['force_stamp'])
                        if sim[0]-good>=CONFIRM_S and len(confirm_stamps)>=5:confirmed=True;break
                    else:good=None;confirm_stamps.clear()
                event['confirmed']=confirmed;metadata['contact_event']=event
            else:h=last_h
            if confirmed:
                regulation_enabled=True
                reg=NormalRegulator(h,float(n@(s['F']-baseline)),s['force_stamp'],sim[0])
                print('START STATIONARY FORCE REGULATION: ramp to 5 N; hold 5 s within +/-0.25 N',flush=True)
                next_report=sim[0]
                while not reg.done and reg.stop_reason is None:
                    next_tick()
                    s,_=tick(q_at(reg.h),'force_ramp',reg.h,True,False,reg=reg)
                    if sim[0]>=next_report:
                        print(f'Fn={rows[-1]["delta_normal_N"]:.3f} N; target={reg.target:.3f} N; '
                              f'filtered={reg.filtered:.3f} N; h_ref={1000*last_h:.3f} mm',flush=True)
                        next_report=sim[0]+1.
                regulation_pass=reg.done and reg.stop_reason is None
                regulation_reason='5 N hold completed' if regulation_pass else reg.stop_reason
                metadata['regulation_pass']=bool(regulation_pass)
                metadata['regulation_reason']=regulation_reason
                metadata['final_regulation_reference_gap_mm']=1000*last_h
                if regulation_pass:
                    # Unique force timestamps over the final continuous in-band window.
                    good_start=reg.good_since-start
                    window={r['force_sample_stamp_s']:r for r in rows if r['elapsed_sim_s']>=good_start-1e-9
                            and r['stage']=='force_hold'}
                    values=np.array([r['delta_normal_N'] for r in window.values()])
                    metadata['hold_metrics']=dict(duration_s=float(sim[0]-reg.good_since),samples=len(values),
                        mean_N=float(values.mean()),std_N=float(values.std()),min_N=float(values.min()),
                        max_N=float(values.max()),rmse_N=float(np.sqrt(np.mean((values-TARGET_N)**2))),
                        max_abs_error_N=float(np.max(abs(values-TARGET_N))))
                print('REGULATION: '+str(regulation_reason),flush=True)
                h=last_h
            print('RETRACT: '+('after regulation' if confirmed else 'no sustained contact'),flush=True)
            normal_move(h,NEAR,RETRACT_S,'retract_to_baseline',False)
            settled(q_at(NEAR),'release_settle',NEAR,True,False)
            release,_=hold(NEAR,.5,'release',False)
            released=max(np.linalg.norm(s['F']-baseline) for s in release)<=RELEASE_N
            metadata['release_pass']=bool(released)
            require(released,'Force did not release at the verified precontact position')
            normal_move(NEAR,hover,DESCENT_S,'retract_to_hover')
            settled(q_at(hover),'hover_settle',hover,True)
            approach(reverse=True)
            if regulation_pass:
                result='PASS';reason='5 N stationary hold passed, force released, returned home'
            elif confirmed:
                result='REGULATION_FAIL';reason=str(regulation_reason)+'; retracted and returned home'
            else:
                result='NO_CONTACT';reason='No sustained force signature within bounded search; retracted and returned home'
    except KeyboardInterrupt:reason='Interrupted by operator'
    except Exception as exc:reason=str(exc)
    finally:
        if logfile:logfile.close()
        if pub is not None:node.destroy_publisher(pub)
        metadata.update(result=result,reason=reason,commands_sent=sent,samples=len(rows),
                        warning='Sampled simulation test only; force measured through K3D40 pipeline with local bias subtraction, not independently calibrated contact pressure or collision-event measurement. Abort stops publishing, not the effort controller; pause/stop Gazebo. No human-contact use.')
        if rows:
            finite=[r['delta_normal_N'] for r in rows if np.isfinite(r['delta_normal_N'])]
            metadata.update(peak_force_N=max(r['force_norm_N'] for r in rows),
                            peak_delta_normal_N=max(finite) if finite else None,
                            min_center_plane_gap_mm=min(r['center_gap_mm'] for r in rows if r['stage'] in ('descent','precontact_settle','baseline','search','contact_confirm','force_ramp','force_hold','retract_to_baseline')) if any(r['stage']=='descent' for r in rows) else None,
                            max_TCP_error_mm=max(r['error_mm'] for r in rows),
                            peak_abs_torque_Nm=[max(abs(r[f'tau{i}_Nm']) for r in rows) for i in range(1,4)])
        summary.write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    print(f'{result}: {reason}',flush=True)
    if sent and result=='ABORT':print('ABORT: no more targets. Pause/stop Gazebo now; controller may hold last target.',file=sys.stderr)
    if a.plot and rows:plot(csvpath)
    return 0 if result in ('PASS','PREFLIGHT_PASS') else 1


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--plan-dir',type=Path,default=Path('results/approach_plan_mesh'))
    ap.add_argument('--urdf',type=Path,default=Path('results/model/robot.urdf'))
    ap.add_argument('--sdf',type=Path,default=Path('../../worlds/smm_interaction_massage_mesh.sdf'))
    ap.add_argument('--out',type=Path,required=True)
    mode=ap.add_mutually_exclusive_group();mode.add_argument('--execute',action='store_true');mode.add_argument('--offline-only',action='store_true')
    ap.add_argument('--plot',action='store_true')
    a=ap.parse_args()
    # Reuse M06 bounds unchanged; only the intended pair receives a contact exemption.
    a.world_guard_m=.003;a.self_guard_m=.001;a.error_guard_mm=5.;a.joint_guard_rad=.03
    a.condition_limit=100.;a.feedback_timeout_s=.5;a.wall_stall_s=30.;a.wall_startup_s=90.
    plan=load(a)
    if a.offline_only:
        a.out.mkdir(parents=True,exist_ok=True);p=a.out/'m08_offline.json'
        require(not p.exists(),'Choose a fresh --out directory');p.write_text(json.dumps(dict(result='OFFLINE_PASS',**plan[1][-1]),indent=2)+'\n');return 0
    return run(a,plan)

if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:sys.exit(130)
    except Exception as exc:print(f'ERROR: {exc}',file=sys.stderr);sys.exit(1)
