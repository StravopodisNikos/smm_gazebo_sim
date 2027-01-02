#!/usr/bin/env python3
"""Gazebo-only 3R SMM free-space rectangle. Default: live preflight, no commands.
Use the active controller's exact live URDF, joint order and simulation clock.
No reference publisher is created until all preflight checks pass.
Hard guard abort stops publishing, not the effort controller; pause/stop Gazebo.
"""
import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import shutil
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
from cartesian_model import Robot, Screen, read_world, digest
from cartesian_trajectory_reference import RectangleReference
from cartesian_rectangle_plan import plan, require, write_json, MARGIN, CONDITION

NS='/smm_cartesian_controller'
POSE_COMMAND=NS+'/desired_cartesian_pose'
TRAJECTORY_COMMAND=NS+'/desired_cartesian_trajectory'
DESIRED_STATE=NS+'/desired_cartesian_state'
APPLIED_REFERENCE=NS+'/applied_cartesian_setpoint'
RIDOSC_STAR='smm_controllers/CartesianRobustInvDynStarController'
RIDOSC='smm_controllers/CartesianRobustInvDynController'
CONTROLLERS={'ridosc_star': RIDOSC_STAR, 'ridosc': RIDOSC}
ADAPTIVE_DIAG=('adaptive_rho','adaptive_wrench')
ROBUST_DIAG=('nominal_wrench','robust_wrench','sliding_variable')
NODE='cartesian_rectangle_benchmark'
HZ=50.
RUNTIME_SPEED=.30
ERROR_GUARD_MM=5.
JOINT_ERROR_GUARD=.05
PARAM_KEYS=['joints','fixed_frame','use_sim_time','hold_initial_position','reference_timeout_s',
            'kinematics_data_dir','dynamics_data_dir','adaptive_enabled','adaptive_deadzone',
            'kp_position','kd_position','lambda_position','k1_position','k2_position',
            'kp_orientation','kd_orientation','lambda_orientation','k1_orientation','k2_orientation',
            'adaptive_gain_position','adaptive_gain_orientation','adaptive_leakage_position','adaptive_leakage_orientation',
            'adaptive_rho_initial_position','adaptive_rho_initial_orientation','adaptive_rho_min_position',
            'adaptive_rho_min_orientation','adaptive_rho_max_position','adaptive_rho_max_orientation',
            'condition_soft_limit','condition_hard_limit','orientation_condition_scaling',
            'operational_dynamics_method','operational_damping','task_acceleration_scale','tanh_kappa',
            'enforce_velocity_limits','joint_velocity_limits','joint_effort_limits','update_rate',
            'effort_limit','gravity_representation','velocity_brake_gain','velocity_soft_margin',
            'gravity_representation','effort_limit','default_velocity_limit','velocity_soft_margin',
            'velocity_brake_gain','x_des','orientation_des',
            'publish_full_debug_state','publish_current_state','publish_desired_state','publish_error_state']
DIAG=('adaptive_rho','adaptive_wrench','nominal_wrench','robust_wrench','sliding_variable',
      'jacobian_singular_values','jacobian_column_norms','joint_torque_breakdown')
OPTIONAL_METRICS=('/smm/kinematic_manipulability_ellipsoid_trans_ndof',
                  '/smm/dynamic_manipulability_ellipsoid_trans_ndof')
JOINT_NAMES=['base_plate__base_link','active_module_a_1__active_module_b_1','active_module_a_2__active_module_b_2']


def plain(value):
    """JSON serialization for ROS arrays/dicts without losing field names."""
    if isinstance(value,dict):return {k:plain(v) for k,v in value.items()}
    if isinstance(value,(str,bytes)):return value if isinstance(value,str) else list(value)
    if hasattr(value,'tolist'):return plain(value.tolist())
    if isinstance(value,(int,float,bool)) or value is None:
        if isinstance(value,float) and not math.isfinite(value):return None
        return value
    if hasattr(value,'__iter__'):return [plain(v) for v in value]
    raise TypeError(f'Unsupported diagnostic value {type(value)}')


def ordered(msg,names,field):
    v=getattr(msg,field)
    require(len(msg.name)==len(v) and len(set(msg.name))==len(msg.name) and set(names)<=set(msg.name),
            'Missing/duplicate JointState '+field)
    x=np.array([v[list(msg.name).index(n)] for n in names],float)
    require(np.isfinite(x).all(),'Nonfinite '+field)
    return x


def xyz(v):
    x=np.array([v.x,v.y,v.z],float)
    require(np.isfinite(x).all(),'Nonfinite Cartesian feedback')
    return x


def stamp(msg):
    s=msg.header.stamp
    return s.sec+s.nanosec*1e-9


def vec3(msg):
    """Standard diagnostic shapes: preserve raw payload even when unknown."""
    for v in (getattr(msg,'data',None),getattr(msg,'vector',None),getattr(msg,'point',None),
              getattr(getattr(msg,'wrench',None),'force',None),getattr(msg,'force',None),
              getattr(msg,'effort',None),msg):
        try:
            if all(hasattr(v,k) for k in 'xyz'):x=xyz(v)
            else:x=np.asarray(v,float)
            if x.shape==(3,) and np.isfinite(x).all():return x
        except (ValueError,TypeError,RuntimeError):pass
    return np.full(3,np.nan)


def plot(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8'))
    if len(d)==0:return
    adaptive='rho_x' in d.dtype.names
    t=d['elapsed_sim_s']; fig,ax=plt.subplots(6 if adaptive else 4,1,
                                               figsize=(11,15 if adaptive else 10),sharex=True)
    for k in 'xyz':
        ax[0].plot(t,1000*d[f'{k}_m'],label=k+' measured')
        ax[0].plot(t,1000*d[f'ref_{k}_m'],'--',label=k+' reference')
    ax[0].set_ylabel('TCP [mm]');ax[1].plot(t,d['error_mm'],label='TCP error')
    ax[1].axhline(ERROR_GUARD_MM,color='red',ls=':',label='Guard');ax[1].set_ylabel('Error [mm]')
    for i,k in enumerate('xyz',1):
        ax[2].plot(t,d[f'tau{i}_Nm'],label=f'J{i}')
        if adaptive:
            ax[4].plot(t,d[f'rho_{k}'],label=k)
            ax[5].plot(t,d[f'adaptive_wrench_{k}'],label=k)
    ax[2].set_ylabel('Command effort [Nm]');ax[3].plot(t,d['condition'],label='Controller')
    ax[3].plot(t,d['fk_condition'],'--',label='Independent FK')
    ax[3].set_ylabel('Condition')
    if adaptive:
        ax[4].set_ylabel('Adaptive rho')
        ax[5].set_ylabel('Adaptive force [N]')
    ax[-1].set_xlabel('Simulation time [s]')
    for a in ax:
        a.grid(alpha=.25);a.legend(ncol=3,fontsize=8)
        for i in np.flatnonzero(d['stage'][1:]!=d['stage'][:-1])+1:a.axvline(t[i],color='gray',alpha=.15)
    fig.tight_layout();fig.savefig(path.with_name('rectangle_tracking.png'),dpi=160);plt.close(fig)
    s=d[np.char.startswith(d['stage'].astype(str),'side_')]
    if len(s):
        fig,ax=plt.subplots(figsize=(7,6))
        ax.plot(1000*s['ref_x_m'],1000*s['ref_y_m'],'--',label='Reference',lw=2)
        ax.plot(1000*s['x_m'],1000*s['y_m'],label='Measured')
        ax.set(xlabel='World X [mm]',ylabel='World Y [mm]',aspect='equal');ax.grid(alpha=.25);ax.legend()
        fig.tight_layout();fig.savefig(path.with_name('rectangle_xy.png'),dpi=160);plt.close(fig)


def run(a,out,world,meta):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    from geometry_msgs.msg import PoseStamped, Transform, Twist
    from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from rosgraph_msgs.msg import Clock
    from controller_manager_msgs.srv import ListControllers

    # SMM_UNCERTAINTY_HARNESS_V1
    from smm_uncertainty import Experiment, is_perturbed_world
    require(bool(a.uncertainty_case)==is_perturbed_world(world),
            "Use --uncertainty-case exactly when running the generated perturbation world")
    experiment=None
    rclpy.init(args=[])
    n=Node(NODE)
    plugin=CONTROLLERS[a.controller]
    label=a.controller.upper()
    is_ridosc_star=a.controller=='ridosc_star'
    command = POSE_COMMAND if a.reference_mode == 'pose' else TRAJECTORY_COMMAND
    other_command = TRAJECTORY_COMMAND if command == POSE_COMMAND else POSE_COMMAND
    meta['reference_mode'] = a.reference_mode
    meta['command_topic'] = command
    sim=None;clock=None;clock_wall=time.monotonic();reset=False
    states={};rx={};subs=[];pub=None;sent=False;rows=[]
    logfile=None;diagfile=None;start=None;last_tick=None
    started_wall=time.monotonic()
    def clock_cb(msg):
        nonlocal sim,clock,clock_wall,reset
        s=msg.clock.sec+1e-9*msg.clock.nanosec
        if sim is not None and s<sim-1e-8:reset=True
        if sim!=s:clock_wall=time.monotonic()
        sim=s;clock=msg.clock
    def callback(key):
        def cb(msg):
            states[key]=msg;rx[key]=(sim,time.monotonic())
        return cb
    subs.append(n.create_subscription(Clock,'/clock',clock_cb,qos_profile_sensor_data))
    for k,typ,topic in [('p',PoseStamped,NS+'/current_cartesian_state'),
                         ('q',JointState,'/joint_states'),('tau',JointState,NS+'/commanded_torque'),
                         ('cond',Float64,NS+'/jacobian_condition')]:
        subs.append(n.create_subscription(typ,topic,callback(k),qos_profile_sensor_data))
    def spin(guard=True):
        require(rclpy.ok(),'ROS shutdown')
        rclpy.spin_once(n,timeout_sec=.005)
        require(not reset,'Simulation clock reset')
        if guard and sim is not None:require(time.monotonic()-clock_wall<30,'Simulation clock stalled')
    def wait_for(pred,label,timeout,guard=True):
        deadline=time.monotonic()+timeout
        while not pred():
            require(time.monotonic()<deadline,'Timeout: '+label);spin(guard)
    def future(f,label):
        wait_for(f.done,label,30,False)
        require(f.result() is not None,'Service failed: '+label)
        return f.result()
    def params(node,keys):
        c=AsyncParameterClient(n,node)
        wait_for(c.services_are_ready,node+' parameter services',a.startup_timeout,False)
        r=future(c.get_parameters(keys),node)
        require(len(r.values)==len(keys),'Incomplete parameter reply')
        return {k:plain(parameter_value_to_python(v)) for k,v in zip(keys,r.values)}
    def fresh(k):
        if k not in rx or sim is None:return False
        t,wall=rx[k]
        return t is not None and -.01<=sim-t<=.5 and time.monotonic()-wall<=5.
    def graph_ok(own=False):
        actual=[p.node_name for p in n.get_publishers_info_by_topic(command)]
        expect=[NODE] if own else []
        require(sorted(actual)==sorted(expect),f'Unexpected command publishers: {actual}; expected {expect}')
        require(not n.get_publishers_info_by_topic(other_command),'Competing command publisher')
        require([p.node_name for p in n.get_publishers_info_by_topic(DESIRED_STATE)]==[NS[1:]],
                'Desired state is telemetry only; unexpected publisher')
        require(not any(s.node_name==NS[1:] for s in n.get_subscriptions_info_by_topic(DESIRED_STATE)),
                'Controller still subscribes to its own desired-state telemetry')
        require(any(s.node_name==NS[1:] for s in n.get_subscriptions_info_by_topic(command)),
                'Controller does not subscribe to selected command topic')
        require(any(p.node_name==NS[1:] for p in n.get_publishers_info_by_topic(APPLIED_REFERENCE)),
                'Missing applied-reference telemetry')
    try:
        c=n.create_client(ListControllers,'/controller_manager/list_controllers')
        wait_for(c.service_is_ready,'controller manager',a.startup_timeout,False)
        deadline=time.monotonic()+a.startup_timeout
        while True:
            controllers=future(c.call_async(ListControllers.Request()),'active controllers').controller
            active=[x for x in controllers if x.name==NS[1:] and x.state=='active']
            if active:
                require(len(active)==1 and active[0].type==plugin,
                        f'Expected {plugin}, active plugin is {active[0].type}')
                break
            require(time.monotonic()<deadline,f'{label} did not become active')
            until=time.monotonic()+.25
            while time.monotonic()<until:spin(False)
        n.destroy_client(c)
        keys=[k for k in PARAM_KEYS if is_ridosc_star or not k.startswith('adaptive_')]
        p=params(NS,keys);meta['controller_parameters']=p
        require(p['fixed_frame']=='world' and p['use_sim_time'] is True and p['hold_initial_position'] is True,
                'Require world frame, simulation time and hold-initial-position')
        if is_ridosc_star:
            require(p['adaptive_enabled']==(a.adaptive=='on'),'Adaptive mode mismatch: change source defaults and respawn for the requested test')
        require(p['orientation_condition_scaling'] is True and p['enforce_velocity_limits'] is True,
                'Expected existing velocity and conditioning safeguards')
        names=p['joints'];require(isinstance(names,list) and len(names)==3 and len(set(names))==3,'Expected 3 active joints')
        xml=params('/robot_state_publisher',['robot_description'])['robot_description']
        require(isinstance(xml,str) and 'gz_ros2_control' in xml,'Expected live Gazebo ros2_control URDF')
        urdf=out/'live_robot.urdf';urdf.write_text(xml)
        meta['urdf_sha256']=digest(urdf);robot=Robot(urdf,names)
        lim=np.minimum(robot.effort,np.asarray(p['joint_effort_limits'],float))
        vlim=np.minimum(np.minimum(robot.vmax,np.asarray(p['joint_velocity_limits'],float)),RUNTIME_SPEED)
        require(lim.shape==vlim.shape==(3,) and np.isfinite(lim).all() and np.isfinite(vlim).all()
                and np.all(lim>0) and np.all(vlim>0),'Invalid live joint limits')
        require(p['kinematics_data_dir']==p['dynamics_data_dir'],'Kinematics/dynamics data differ')
        src=Path(p['kinematics_data_dir']);require(src.is_dir(),'Missing synthesis folder')
        files=sorted(f for f in src.iterdir() if f.is_file() and f.suffix in ('.yaml','.yml','.xacro'))
        require(len(files)>0 and (src/'active_joint_names.yaml').is_file(),'Missing synthesis inputs')
        import yaml
        jnames=yaml.safe_load((src/'active_joint_names.yaml').read_text())
        if isinstance(jnames,dict):jnames=next((jnames[k] for k in ('active_joint_names','joint_names','joints') if k in jnames),None)
        require(jnames==names,'Generated active joint names differ from live controller')
        dst=out/'synthesis_snapshot';dst.mkdir()
        hashes={str(f):digest(f) for f in files}
        for f in files:shutil.copy2(f,dst/f.name)
        require(all(digest(dst/Path(f).name)==h for f,h in hashes.items()),'Synthesis changed during snapshot')
        meta['synthesis_sha256']=hashes
        if a.uncertainty_case:
            experiment=Experiment(a.uncertainty_case,world,src,xml,names,out)
            meta['uncertainty']={'case_sha256':experiment.p['case_sha256'],
                                 'plant_manifest':experiment.p}
            wait_for(experiment.ready,'Gazebo joint-disturbance plugin READY',a.startup_timeout,False)
        shutil.copy2(world,out/'world.sdf')
        scene,planes=read_world(world);screen=Screen(robot,scene,planes,.003,.001)
        meta.update(joint_names=names,effort_guard_Nm=lim.tolist(),velocity_guard_rad_s=vlim.tolist())
        topics=[NS+'/'+k for k in DIAG if is_ridosc_star or k not in ADAPTIVE_DIAG]+[APPLIED_REFERENCE]
        required_diag=ROBUST_DIAG+(ADAPTIVE_DIAG if is_ridosc_star else ())
        if a.require_torque_breakdown:
            required_diag += ('joint_torque_breakdown',)
        meta['require_torque_breakdown'] = bool(a.require_torque_breakdown)
        wait_for(lambda:all(NS+'/'+k in dict(n.get_topic_names_and_types()) for k in required_diag),
                 f'{label} controller diagnostics',a.startup_timeout,False)
        wait_for(lambda:APPLIED_REFERENCE in dict(n.get_topic_names_and_types()),
                 'applied Cartesian setpoint telemetry',a.startup_timeout,False)
        graph=dict(n.get_topic_names_and_types())
        observed={}
        for topic in topics+list(OPTIONAL_METRICS):
            if topic not in graph:continue
            ts=graph[topic];require(len(ts)==1,'Ambiguous diagnostic type '+topic)
            key=topic.split('/')[-1];observed[key]=dict(topic=topic,type=ts[0])
            subs.append(n.create_subscription(get_message(ts[0]),topic,callback(key),qos_profile_sensor_data))
        meta['diagnostic_topics']=observed
        core=('p','q','tau','cond','applied_cartesian_setpoint')+required_diag
        wait_for(lambda:all(fresh(k) for k in core),'fresh feedback',a.startup_timeout,False)
        wait_for(lambda:any(p.node_name==NS[1:] for p in n.get_publishers_info_by_topic(DESIRED_STATE))
                 and any(p.node_name==NS[1:] for p in n.get_publishers_info_by_topic(APPLIED_REFERENCE))
                 and any(p.node_name==NS[1:] for p in n.get_subscriptions_info_by_topic(command)),
                 'controller command interfaces',20,False)
        graph_ok()

        def synchronized_feedback():
            if not all(fresh(k) for k in core):
                return False

            for k in ('p', 'q', 'tau'):
                msg_stamp = stamp(states[k])
                age = sim - msg_stamp

                if -.05 <= age <= .5:
                    continue

                # Preserve compatibility with wall-stamped torque telemetry.
                if k == 'tau':
                    if -.05 <= time.time() - msg_stamp <= 2.0:
                        continue

                return False

            return True

        def sample():
            require(all(fresh(k) for k in core),'Missing/stale live feedback')
            if a.require_torque_breakdown:
                age = sim - stamp(states['joint_torque_breakdown'])
                require(-.05 <= age <= .10, 'Stale joint torque breakdown timestamp')
            require(states['p'].header.frame_id=='world','Unexpected pose frame')
            for k in ('p','q','tau'):
                age=sim-stamp(states[k])
                if k=='tau' and not(-.05<=age<=.5):
                    require(-.05<=time.time()-stamp(states[k])<=2.,'Stale torque timestamp')
                else:require(-.05<=age<=.5,f'Stale {k} timestamp: {age:.3f}s')
            pos=xyz(states['p'].pose.position);q=ordered(states['q'],names,'position')
            dq=ordered(states['q'],names,'velocity');tau=ordered(states['tau'],names,'effort')
            cond=float(states['cond'].data);W,pfk,J=robot.fk(q);kc=float(np.linalg.cond(J))
            require(np.isfinite(cond) and 1<=cond<=CONDITION and kc<=CONDITION,'Jacobian guard')
            require(np.linalg.norm(pos-pfk)<=.002,'Measured TCP and live URDF FK mismatch')
            require(np.all(q>robot.lo+MARGIN) and np.all(q<robot.hi-MARGIN),'Joint margin guard')
            require(
                np.all(abs(dq) <= vlim),
                f'Joint velocity guard: '
                f'measured={dq.tolist()} rad/s, '
                f'limits={vlim.tolist()} rad/s'
            )
            require(np.all(abs(tau)<lim),'Commanded torque reached effort guard')
            w,s,fail=screen.evaluate(W);require(not fail,f'Non-contact geometry guard: {fail[:1]}')
            return pos,q,dq,tau,cond,kc,w,s,np.sign(np.linalg.det(J))

        def stable(reference=None):
            begin=sim;good=None;ref=reference
            while True:
                spin()
                wait_for(
                    synchronized_feedback,
                    'synchronized stationary feedback',
                    5.,
                    True
                )
                s=sample()
                if ref is None:ref=s[1].copy()
                if np.max(abs(s[2]))<=.01 and np.max(abs(s[1]-ref))<=.001:
                    if good is None:good=sim
                    if sim-good>=.5:return s
                else:good=None
                require(sim-begin<10,'Robot not stationary at starting configuration')
        initial=stable();qhome=initial[1].copy();meta['initial_tcp_m']=initial[0].tolist()
        meta['initial_q_rad']=qhome.tolist()
        # Explicit output as soon as the live-state provenance is captured.
        write_json(out/'rectangle_summary.json',meta)
        print(f'{label} LIVE STATE PASS; planning from',qhome.tolist(),flush=True)
        report,path=plan(robot,world,qhome,out,a.side,a.side_y,a.side_duration,a.direction,a.start_xyz,a.transit_duration,a.placement,a.search_seeds,a.seed_step)
        meta['offline_plan']=report
        require(np.all(np.asarray(report['peak_reference_joint_speed_rad_s']) <= vlim),
                'Planned speed exceeds live joint-velocity cap')
        # The robot held its initial pose during offline planning. Discard old messages.
        # Re-synchronize ROS telemetry after blocking offline planning.
        states.clear()
        rx.clear()
        clock_wall = time.monotonic()

        print("Waiting for synchronized telemetry after planning...", flush=True)

        wait_for(
            synchronized_feedback,
            'synchronized feedback after planning',
            30,
            False
        )

        print("Telemetry synchronized.", flush=True)

        stable(qhome)
        graph_ok()
        require(all(Path(f).is_file() and digest(f)==h for f,h in hashes.items()),'Synthesis changed during planning')
        require(digest(world)==report['world_sha256'],'World file changed during planning')
        require(digest(path)==report['plan_csv_sha256'],'Plan changed after screening')
        write_json(out/'rectangle_summary.json',meta)
        print(f'{label} PREFLIGHT PASS:',out,flush=True)
        if not a.execute:
            meta.update(result='PREFLIGHT_PASS',reason='No commands published');return 0

        d=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8'))
        t=d['time_s'];qs=np.column_stack([d[f'q{i}_rad'] for i in range(1,4)])
        reference=RectangleReference(report,t,qs)
        sign=initial[-1]
        pub=n.create_publisher(
            PoseStamped if a.reference_mode == 'pose' else MultiDOFJointTrajectory,
            command, 1)
        wait_for(lambda:len(n.get_publishers_info_by_topic(command))==1 and pub.get_subscription_count()>0,
                 'reference publisher discovery',10)
        graph_ok(True)
        logfile=(out/'rectangle_tracking.csv').open('x',newline='')
        diagfile=(out/'rectangle_diagnostics.jsonl').open('x')
        # Refresh telemetry after publisher discovery and opening log files.
        wait_for(
            synchronized_feedback,
            'synchronized telemetry before execution',
            30,
            False
        )

        stable(qhome)

        writer = None
        start = sim
        last_tick = sim - 1/HZ
        next_report = 0.
        last_graph = 0.
        last_wall_tick = time.perf_counter()

        total = float(t[-1])
        done_since = None
        # SMM_UNCERTAINTY_HARNESS_RANDOM_V2
        if experiment is not None:
            # Profile uses total task duration ONLY. The random generator never sees the path.
            experiment.prepare_profile(total)
            stable(qhome)
            start=sim+.25
            meta['uncertainty'].update(start_sim_s=start,end_sim_s=start+total,
                                       duration_s=total,profile_sha256=experiment.profile_sha256)
            experiment.arm(sim,start,total)
            while sim<start:
                spin()
                experiment.tick(sim)
            require(experiment.status()=='ARMED','Random disturbance failed to arm before task start')
            require(sim-start<=.10,'Random disturbance task start missed timing budget')
            last_tick=sim-1/HZ

        last_wall_tick = time.perf_counter()

        while True:
            wait_start = time.perf_counter()

            while True:
                dt_sim = sim - last_tick
                dt_wall = time.perf_counter() - last_wall_tick
                ready = synchronized_feedback()

                require(
                    dt_sim <= .10 + 1e-9,
                    f'Timing budget exceeded: '
                    f'sim_dt={1000*dt_sim:.1f} ms, '
                    f'wall_dt={1000*dt_wall:.1f} ms, '
                    f'synchronized={ready}'
                )

                if dt_sim >= 1/HZ - 1e-8 and ready:
                    break

                require(
                    time.perf_counter() - wait_start < 1.0,
                    'Timed out waiting for synchronized command tick'
                )

                spin()

            last_wall_tick = time.perf_counter()
            last_tick = sim
            if experiment is not None:
                experiment.tick(sim)
            elapsed = sim - start
            tt = min(elapsed, total)
            if elapsed-last_graph>=1.:
                graph_ok(True);last_graph=elapsed
            stage,qref,pref,W,J,vref,wref,aref,alref=reference.evaluate(robot,elapsed)
            pfk=W['tcp'][:3,3]
            quat=Rotation.from_matrix(W['tcp'][:3,:3]).as_quat()
            require(np.isfinite(np.r_[qref,pref,vref,wref,aref,alref]).all(),
                    'Nonfinite desired trajectory')
            require(np.all(qref>robot.lo+MARGIN) and np.all(qref<robot.hi-MARGIN),
                    'Reference joint margin')
            require(np.all(np.abs(np.linalg.solve(J,vref))<=vlim+1e-9),
                    'Reference joint velocity')
            if a.reference_mode == 'pose':
                vref,wref,aref,alref=(np.zeros(3) for _ in range(4))
            elif a.reference_mode == 'velocity':
                aref,alref=np.zeros(3),np.zeros(3)
            require(np.linalg.norm(pfk-pref)<=2.5e-5 and np.linalg.cond(J)<=CONDITION and np.linalg.det(J)*sign>0,
                    'Interpolated reference FK/branch guard')
            _,_,fail=screen.evaluate(W);require(not fail,'Interpolated reference geometry guard')
            pos,q,dq,tau,cond,kc,w,s,branch=sample()
            err=1000*float(np.linalg.norm(pref-pos));qe=float(np.max(abs(q-qref)))
            row=dict(elapsed_sim_s=elapsed,stage=stage,error_mm=err,joint_error_rad=qe,condition=cond,
                     fk_condition=kc,world_sep_bound_m=w,self_sep_bound_m=s)
            common={key:vec3(states[key]) for key in ROBUST_DIAG}
            require(all(np.isfinite(v).all() for v in common.values()),'Invalid robust diagnostics')
            if is_ridosc_star:
                rho=vec3(states['adaptive_rho']);adw=vec3(states['adaptive_wrench'])
                require(np.isfinite(rho).all() and np.isfinite(adw).all(),'Invalid adaptive diagnostics')
            for i,k in enumerate('xyz'):
                row.update({f'{k}_m':pos[i],f'ref_{k}_m':pref[i],f'q{i+1}_rad':q[i],f'qref{i+1}_rad':qref[i],
                            f'dq{i+1}_rad_s':dq[i],f'tau{i+1}_Nm':tau[i]})
                for key,value in common.items():
                    row[f'{key}_{k}']=value[i]
                if is_ridosc_star:
                    row.update({f'rho_{k}':rho[i],f'adaptive_wrench_{k}':adw[i]})
            applied=states['applied_cartesian_setpoint']
            require(len(applied.points)==1 and len(applied.points[0].velocities)==1
                    and len(applied.points[0].accelerations)==1,'Invalid applied-reference telemetry')
            applied_v=xyz(applied.points[0].velocities[0].linear)
            applied_a=xyz(applied.points[0].accelerations[0].linear)
            row['applied_reference_stamp_s']=stamp(applied)
            for i,k in enumerate('xyz'):
                row.update({f'ref_v{k}_m_s':vref[i],f'ref_a{k}_m_s2':aref[i],
                            f'ref_omega_{k}_rad_s':wref[i],f'ref_alpha_{k}_rad_s2':alref[i],
                            f'applied_ref_v{k}_m_s':applied_v[i],f'applied_ref_a{k}_m_s2':applied_a[i]})
            if writer is None:writer=csv.DictWriter(logfile,fieldnames=row.keys());writer.writeheader()
            writer.writerow(row);logfile.flush();rows.append(row)
            diag={k:dict(rx_sim_s=rx[k][0],fields=plain(message_to_ordereddict(states[k])))
                  for k in observed if fresh(k)}
            diagfile.write(json.dumps(dict(elapsed_sim_s=elapsed,stage=stage,diagnostics=diag),allow_nan=False)+'\n')
            diagfile.flush()
            require(branch==sign and err<=ERROR_GUARD_MM and qe<=JOINT_ERROR_GUARD,
                    f'Tracking guard: {err:.3f} mm, {qe:.4f} rad')
            if a.reference_mode == 'pose':
                msg=PoseStamped();msg.header.stamp=clock;msg.header.frame_id='world'
                msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,pref)
                msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=map(float,quat)
            else:
                msg=MultiDOFJointTrajectory()
                msg.header.stamp=clock;msg.header.frame_id='world';msg.joint_names=['tcp']
                pt=MultiDOFJointTrajectoryPoint()
                tf=Transform();vel=Twist();acc=Twist()
                tf.translation.x,tf.translation.y,tf.translation.z=map(float,pref)
                tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w=map(float,quat)
                vel.linear.x,vel.linear.y,vel.linear.z=map(float,vref)
                vel.angular.x,vel.angular.y,vel.angular.z=map(float,wref)
                acc.linear.x,acc.linear.y,acc.linear.z=map(float,aref)
                acc.angular.x,acc.angular.y,acc.angular.z=map(float,alref)
                pt.transforms=[tf];pt.velocities=[vel];pt.accelerations=[acc]
                msg.points=[pt]  # time_from_start is zero: immediate streamed sample
            pub.publish(msg);sent=True
            if elapsed>=next_report:
                extra=f' rho={np.round(rho,4).tolist()}' if is_ridosc_star else ''
                print(f'{stage} {tt:.2f}/{total:.2f}s: error={err:.3f} mm cond={cond:.2f}{extra}',flush=True)
                next_report=elapsed+2.
            if elapsed>=total:
                if err<=1. and qe<=.005 and np.max(abs(dq))<=.01:
                    if done_since is None:done_since=sim
                    if sim-done_since>=1.:break
                else:done_since=None
                require(elapsed-total<10.,'Final home failed to settle')
        if experiment is not None:
            meta['uncertainty']=experiment.finish()
        stroke=[r for r in rows if r['stage'].startswith('side_')]
        e=np.array([r['error_mm'] for r in stroke])
        require(len(e)>0,'No rectangle samples')
        meta.update(result='PASS',reason='Complete screened rectangle, returned to home and settled',
                    stroke_metrics=dict(samples=len(stroke),rmse_mm=float(np.sqrt(np.mean(e**2))),
                        mean_mm=float(e.mean()),max_mm=float(e.max()),p95_mm=float(np.percentile(e,95))),
                    max_abs_torque_Nm=[max(abs(r[f'tau{i}_Nm']) for r in rows) for i in range(1,4)],
                    peak_condition=max(r['condition'] for r in rows))
        return 0
    except KeyboardInterrupt:
        meta.update(result='ABORT',reason='Interrupted by operator');return 130
    except Exception as e:
        meta.update(result='ABORT',reason=str(e));return 1
    finally:
        if experiment is not None:
            try:
                experiment.close()
            except Exception as exc:
                meta.update(result='ABORT',reason='Uncertainty archive failure: '+str(exc))
                print(meta['reason'],file=sys.stderr)
        if logfile:logfile.close()
        if diagfile:diagfile.close()
        if pub is not None:n.destroy_publisher(pub)
        meta.update(commands_sent=sent,samples=len(rows),wall_duration_s=time.monotonic()-started_wall)
        write_json(out/'rectangle_summary.json',meta)
        if rows and a.plot:
            try:plot(out/'rectangle_tracking.csv')
            except Exception as e:print('Plot error:',e,file=sys.stderr)
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        if meta['result']=='ABORT' and sent:
            print('ABORT: no more targets. Pause/stop Gazebo; last effort-controller target may remain active.',file=sys.stderr)
        print(meta['result']+': '+meta.get('reason',''),flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--anatomy',default='A')
    ap.add_argument('--uncertainty-case',type=Path,help='Generated experiment case directory (live simulation only)')
    ap.add_argument('--side',type=float,default=.10,help='Rectangle X side [m]')
    ap.add_argument('--side-y',type=float,default=None,help='Y side [m]; default equals X')
    ap.add_argument('--side-duration',type=float,default=15.)
    ap.add_argument('--transit-duration',type=float,default=20.)
    ap.add_argument('--direction',choices=('auto','pp','pn','np','nn'),default='auto')
    ap.add_argument('--placement',choices=('auto','home'),default='auto')
    ap.add_argument('--start-xyz',nargs=3,type=float,help='Fixed world start (disables translation search)')
    ap.add_argument('--search-seeds',type=int,default=28,help='Number of candidate joint seeds')
    ap.add_argument('--seed-step',type=float,default=.3,help='Joint-grid spacing [rad]')
    ap.add_argument('--controller',
                    choices=tuple(CONTROLLERS),
                    default='ridosc_star',
                    help='Select the actual active plugin (default: ridosc_star)')

    ap.add_argument('--adaptive',
                    choices=('on', 'off'),
                    help='RIDOSC* only: expected live adaptive_enabled '
                        '(default: on); not a parameter setter')
    ap.add_argument('--reference-mode',choices=('pose','velocity','trajectory'),default='trajectory',
                    help='Pose only, desired velocity, or desired velocity and acceleration')
    ap.add_argument('--world',type=Path,help='Actual empty SDF passed to Gazebo')
    ap.add_argument('--out',type=Path,help='Fresh directory, default results/anatomy_LABEL/UTC timestamp')
    ap.add_argument('--startup-timeout',type=float,default=240.)
    ap.add_argument('--plot',action='store_true')
    ap.add_argument('--require-torque-breakdown',action='store_true',
                    help='Require same-cycle torque telemetry during live benchmark')
    mode=ap.add_mutually_exclusive_group()
    mode.add_argument('--execute',action='store_true')
    mode.add_argument('--offline-urdf',type=Path,help='No ROS; screen this model with --home-q')
    ap.add_argument('--home-q',nargs=3,type=float,default=[0.,0.,-.6],help='Offline test only')
    a=ap.parse_args()
    if a.uncertainty_case and a.offline_urdf:
        ap.error('--uncertainty-case is a live simulation experiment')
    if a.controller=='ridosc_star':
        a.adaptive=a.adaptive or 'on'
    elif a.adaptive is not None:
        ap.error('--adaptive applies only to RIDOSC*; omit it for RIDOSC')
    require(bool(re.fullmatch(r'[A-Za-z0-9_-]+',a.anatomy)),'Bad anatomy label')
    a.side_y=a.side if a.side_y is None else a.side_y
    require(all(math.isfinite(x) for x in (a.side,a.side_y,a.side_duration,a.transit_duration,a.startup_timeout)) and
            .05<=a.side<=.20 and .05<=a.side_y<=.20 and 5<=a.side_duration<=30 and
            10<=a.transit_duration<=60 and a.startup_timeout>0 and 1<=a.search_seeds<=124 and .1<=a.seed_step<=.6,'Invalid dimensions/duration')
    if a.start_xyz is not None:require(np.isfinite(a.start_xyz).all(),'Invalid world start')
    if a.world is None:
        from ament_index_python.packages import get_package_share_directory
        a.world=Path(get_package_share_directory('smm_gazebo_sim'))/'worlds'/'smm_empty_world.sdf'
    world=a.world.expanduser().resolve();require(world.is_file(),'Missing empty SDF')
    from smm_uncertainty import is_perturbed_world
    require(bool(a.uncertainty_case)==is_perturbed_world(world),
            'Use --uncertainty-case with the generated perturbation world only')
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    out=(a.out or Path(__file__).resolve().parent/'results'/f'anatomy_{a.anatomy}'/
         f'{a.controller.upper()}_{stamp}').expanduser().resolve()
    out.mkdir(parents=True,exist_ok=False)
    print('RESULTS:',out,flush=True)
    meta=dict(result='RUNNING',anatomy=a.anatomy,controller=CONTROLLERS[a.controller],controller_label=a.controller.upper(),execute=a.execute,
              requested_adaptive=a.adaptive,reference_mode=a.reference_mode,world=str(world),world_sha256=digest(world),
              script_sha256={f.name:digest(f) for f in Path(__file__).parent.glob('cartesian_*.py')},
              warning='Gazebo simulation only. Declared SDF must be the actual running world. Sampled limits are not an emergency stop; no contact or hardware use.')
    write_json(out/'rectangle_summary.json',meta)
    if a.offline_urdf:
        try:
            u=out/'live_robot.urdf';shutil.copy2(a.offline_urdf,u);shutil.copy2(world,out/'world.sdf')
            robot=Robot(u,JOINT_NAMES)
            r,_=plan(robot,world,a.home_q,out,a.side,a.side_y,a.side_duration,a.direction,a.start_xyz,a.transit_duration,a.placement,a.search_seeds,a.seed_step)
            meta.update(result='OFFLINE_PASS',offline_plan=r,reason='No ROS or motion')
            return 0
        except Exception as e:meta.update(result='OFFLINE_FAIL',reason=str(e));print(e,file=sys.stderr);return 1
        finally:write_json(out/'rectangle_summary.json',meta)
    return run(a,out,world,meta)


if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:sys.exit(130)
    except Exception as e:print('ERROR:',e,file=sys.stderr);sys.exit(1)
