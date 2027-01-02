#!/usr/bin/env python3
"""Compare completed 3-DOF SMM free-motion runs without ROS or pandas."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RIDOSC_STAR = 'smm_controllers/CartesianRobustInvDynStarController'
# Historical controller identifier retained for saved experiment compatibility.
LEGACY_RAC = 'smm_controllers/CartesianRobustAdaptiveInvDynController'
RIDOSC = 'smm_controllers/CartesianRobustInvDynController'
PARTS = ('nominal', 'robust', 'adaptive')
EXACT = ('nominal','robust','adaptive','raw','velocity_filter','effort_clamp','commanded')
COLORS = {
    'RIDOSC* off': '#2878b5',
    'RIDOSC* on': '#df7b20',
    'RIDOSC': '#27966a'
}
PART_COLORS = {'nominal':'#2878b5','robust':'#df7b20','adaptive':'#27966a',
               'raw':'#777777','velocity_filter':'#9467bd','effort_clamp':'#c44e52',
               'commanded':'#222222','residual':'#c44e52'}
TRAP = getattr(np, 'trapezoid', None)
if TRAP is None: TRAP = np.trapz


def need(test, message):
    if not test: raise ValueError(message)


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read_json(p):
    return json.loads(Path(p).read_text())


def physical_hash(path):
    # Preserve full expanded URDF, apart from the generated controller parameter
    # filename (the actual controller values are checked separately).
    root = ET.parse(path).getroot()
    for plugin in root.iter('plugin'):
        if 'gz_ros2_control' in (plugin.get('filename','')+' '+plugin.get('name','')):
            for node in plugin.findall('parameters'):
                node.text = 'CONTROLLER_PARAMETER_FILE'
    return hashlib.sha256(ET.canonicalize(ET.tostring(root, encoding='unicode'),
                                          strip_text=True).encode()).hexdigest()


def array(d, names):
    need(all(k in d.dtype.names for k in names), f'Missing CSV columns: {names}')
    x = np.column_stack([d[k].astype(float) for k in names])
    need(np.isfinite(x).all(), f'Nonfinite CSV values in {names}')
    return x


def interpolate(t, x, grid):
    x = np.asarray(x)
    need(grid[0]>=t[0]-1e-9 and grid[-1]<=t[-1]+1e-9, 'Interpolation would extrapolate')
    if x.ndim==1: return np.interp(grid,t,x)
    return np.column_stack([np.interp(grid,t,x[:,j]) for j in range(x.shape[1])])


def interval(t, x, a, b):
    g = np.r_[a,t[(t>a)&(t<b)],b]
    return g,interpolate(t,x,g)


def read_run(label, folder):
    folder=Path(folder).resolve()
    meta=read_json(folder/'rectangle_summary.json')
    need(meta.get('result')=='PASS' and meta.get('execute') is True and meta.get('commands_sent') is True,
         f'{label}: only completed executed PASS runs qualify')
    plan=read_json(folder/'rectangle_plan.json')
    need(plan.get('result')=='PASS',f'{label}: plan did not pass')
    need(plan.get('plan_csv_sha256')==digest(folder/'rectangle_plan.csv'),f'{label}: plan CSV hash mismatch')
    need(meta.get('urdf_sha256')==digest(folder/'live_robot.urdf'),f'{label}: URDF hash mismatch')
    need(meta.get('world_sha256')==digest(folder/'world.sdf'),f'{label}: world hash mismatch')
    names=meta['joint_names']
    need(len(names)==3 and plan['joint_names']==names,f'{label}: not a matching 3-DOF run')
    p=meta['controller_parameters']
    # Identify the expected controller family.
    expected = RIDOSC if label == 'RIDOSC' else RIDOSC_STAR

    # Accept historical RAC identifiers only when reading RIDOSC* experiments.
    accepted_plugins = (
        (RIDOSC,)
        if expected == RIDOSC
        else (RIDOSC_STAR, LEGACY_RAC)
    )

    need(
        meta['controller'] in accepted_plugins,
        f'{label}: wrong controller plugin'
    )

    # Verify the requested adaptive gain tuning state.
    if expected == RIDOSC_STAR:
        need(
            p.get('adaptive_enabled') is (label == 'RIDOSC* on'),
            f'{label}: adaptive_enabled mismatch'
        )
    need(meta.get('reference_mode') in ('pose','velocity','trajectory'),f'{label}: reference mode missing')
    T=float(plan['side_duration_s'])
    lead=(float(plan['duration_s'])-4*T)/2
    need(T>0 and lead>=-1e-7, f'{label}: invalid stage timing')
    lead=max(0.,lead)
    d=np.atleast_1d(np.genfromtxt(folder/'rectangle_tracking.csv',names=True,delimiter=',',dtype=None,encoding='utf-8'))
    t=d['elapsed_sim_s'].astype(float)-lead
    need(len(t)>2 and np.isfinite(t).all() and (np.diff(t)>0).all(),f'{label}: invalid timestamps')
    need(t[0]<=1e-8 and t[-1]>=4*T-1e-8,f'{label}: incomplete stroke coverage')
    # No interpolation across telemetry holes greater than 100 ms inside the stroke.
    inside=(t[:-1]<4*T)&(t[1:]>0)
    need(float(np.max(np.diff(t)[inside]))<=.1001,f'{label}: stroke telemetry gap >100 ms')
    for s in range(1,5):
        need(np.any(d['stage']==f'side_{s}'),f'{label}: missing side {s}')
    path=np.atleast_1d(np.genfromtxt(folder/'rectangle_plan.csv',names=True,delimiter=',',dtype=None,encoding='utf-8'))
    pt=path['time_s'].astype(float)-lead
    need(np.isfinite(pt).all() and (np.diff(pt)>0).all(),f'{label}: nonmonotonic plan times')
    need(abs(pt[0]+lead)<1e-8 and abs(pt[-1]-(4*T+lead))<1e-7,f'{label}: plan duration mismatch')
    need(np.isfinite(d['error_mm'].astype(float)).all() and np.isfinite(d['condition'].astype(float)).all(),
         f'{label}: nonfinite tracking errors or condition')
    return dict(label=label,folder=folder,meta=meta,plan=plan,p=p,names=names,T=T,t=t,d=d,
                pt=pt,pq=array(path,[f'q{i}_rad' for i in range(1,4)]),
                q=array(d,[f'q{i}_rad' for i in range(1,4)]),
                qref=array(d,[f'qref{i}_rad' for i in range(1,4)]),
                dq=array(d,[f'dq{i}_rad_s' for i in range(1,4)]),
                tau=array(d,[f'tau{i}_Nm' for i in range(1,4)]),
                p_actual=array(d,[f'{k}_m' for k in 'xyz']),
                p_ref=array(d,[f'ref_{k}_m' for k in 'xyz']),
                error=d['error_mm'].astype(float),condition=d['condition'].astype(float),
                urdf_physical_hash=physical_hash(folder/'live_robot.urdf'))


def provenance(runs):
    """Report differences, distinguishing controller YAML from robot model YAML."""
    base=runs[0]; issues=[]; notes=[]
    skip={'adaptive_enabled','kinematics_data_dir','dynamics_data_dir'}
    model_exclude={'generated_smm_controllers.yaml','generated_gz_ros2_control.xacro'}
    required=('kp_position','kd_position','lambda_position','k1_position','k2_position',
              'kp_orientation','kd_orientation','lambda_orientation','k1_orientation','k2_orientation',
              'tanh_kappa','task_acceleration_scale','operational_dynamics_method','operational_damping',
              'condition_soft_limit','condition_hard_limit','orientation_condition_scaling',
              'enforce_velocity_limits','joint_velocity_limits','joint_effort_limits','update_rate',
              'gravity_representation','velocity_brake_gain','velocity_soft_margin','effort_limit',
              'reference_timeout_s','hold_initial_position','fixed_frame','use_sim_time')
    for other in runs[1:]:
        def check(good,msg):
            if not good: issues.append(other['label']+': '+msg)
        for k in ('anatomy','world_sha256','reference_mode'):
            check(base['meta'].get(k)==other['meta'].get(k),f'{k} differs')
        check(base['names']==other['names'],'joint order differs')
        check(base['urdf_physical_hash']==other['urdf_physical_hash'],'expanded URDF physical/control structure differs')
        def hashes(r):
            return {Path(k).name:v for k,v in r['meta'].get('synthesis_sha256',{}).items()
                    if Path(k).name not in model_exclude}
        check(bool(hashes(base)) and hashes(base)==hashes(other),'synthesis model hashes differ or absent')
        for k in ('cartesian_model.py','cartesian_rectangle_plan.py','cartesian_trajectory_reference.py','cartesian_rectangle_benchmark.py'):
            a,b=(r['meta'].get('script_sha256',{}).get(k) for r in (base,other))
            if a is None or b is None: notes.append(f'{other["label"]}: script hash not recorded: {k}')
            else: check(a==b,f'script hash differs: {k}')
        for k in required:
            if k not in base['p'] or k not in other['p'] or base['p'][k] is None or other['p'][k] is None:
                notes.append(f'{other["label"]}: cannot verify recorded parameter {k}')
            else: check(base['p'][k]==other['p'][k],f'parameter {k} differs')
        for k in set(base['p']) & set(other['p']):
            if k in required or k in skip: continue
            if k.startswith('adaptive_') and other['label']=='RIDOSC': continue
            check(base['p'][k]==other['p'][k],f'parameter {k} differs')
        check(abs(base['T']-other['T'])<1e-8,'side duration differs')
        for k in ('direction','sides_m','plan_hz','condition_limit','joint_margin_rad',
                  'world_margin_m','self_margin_m','max_reference_speed_rad_s'):
            check(base['plan'].get(k)==other['plan'].get(k),f'plan {k} differs')
        check(np.max(np.abs(np.asarray(base['plan']['corners_m'])-
                            np.asarray(other['plan']['corners_m'])))<=1e-4,'corner difference exceeds 0.1 mm')
        check(np.max(np.abs(np.asarray(base['meta']['initial_q_rad'])-
                            np.asarray(other['meta']['initial_q_rad'])))<=.001,'home difference exceeds 1 mrad')
        if abs(base['T']-other['T'])<1e-8:
            g=np.linspace(0,4*base['T'],1001)
            q0,q1=(interpolate(r['pt'],r['pq'],g) for r in (base,other))
            check(np.max(np.abs(q0-q1))<=.001,'planned joint path difference exceeds 1 mrad')
            v0,v1=(interpolate(r['t'],r['p_ref'],g) for r in (base,other))
            check(np.max(np.linalg.norm(v0-v1,axis=1))<=1e-4,'streamed position reference differs >0.1 mm')
    return issues, sorted(set(notes))


def field_from_diag(record, key, names):
    try:
        f=record['diagnostics'][key]['fields']
        n=f['name'];v=f['effort']
        need(len(n)==len(v) and len(n)==len(set(n)),f'Malformed {key} name/effort')
        a=np.array([v[n.index(x)] for x in names],float)
        need(np.isfinite(a).all(),f'Nonfinite {key}')
        return a
    except (KeyError,ValueError,TypeError):
        return None


def read_decomposition(r, force_reconstructed=False):
    """Exact atomic diagnostic if present; otherwise URDF Jacobian estimate."""
    d=r['d'];t=r['t'];folder=r['folder'];names=r['names']
    diag=folder/'rectangle_diagnostics.jsonl'
    logs={}
    if diag.is_file():
        with diag.open() as f:
            for line in f:
                rec=json.loads(line)
                logs[round(float(rec['elapsed_sim_s']),9)]=rec
    lead=float(r['plan']['duration_s'])/2-2*r['T']
    exact_names=[f'{p}:{j}' for p in EXACT for j in names]
    et=[]; values=[]; stamps=[]
    for i,ti in enumerate(t):
        rec=logs.get(round(float(d['elapsed_sim_s'][i]),9))
        if not rec: continue
        v=field_from_diag(rec,'joint_torque_breakdown',exact_names)
        if v is None: continue
        header=rec['diagnostics']['joint_torque_breakdown']['fields']['header']['stamp']
        st=(int(header['sec']),int(header['nanosec']))
        if stamps and st<=stamps[-1]: continue
        # The atomic sample is indexed by the benchmark row that observed it.
        et.append(ti);values.append(v.reshape(len(EXACT),3));stamps.append(st)
    if et and not force_reconstructed:
        et=np.array(et); a=np.array(values)
        # Interpolate only inside covered interval; the exact atomic data remain
        # archived separately. No inferred zero when coverage is missing.
        if (len(et)>2 and et[0]<=.05 and et[-1]>=4*r['T']-.05 and
            np.max(np.diff(et)[(et[:-1]<4*r['T'])&(et[1:]>0)])<=.101):
            parts={key:a[:,i,:] for i,key in enumerate(EXACT)}
            closure=parts['commanded']-sum(parts[k] for k in (*PARTS,'velocity_filter','effort_clamp'))
            raw_closure=parts['raw']-sum(parts[k] for k in PARTS)
            need(np.max(np.abs(closure))<1e-7 and np.max(np.abs(raw_closure))<1e-7,
                 f'{r["label"]}: exact torque decomposition fails arithmetic closure')
            parts['residual']=closure
            if r['label'] != 'RIDOSC* on':
                need(np.max(np.abs(parts['adaptive']))<=1e-9,'Adaptive torque nonzero in fixed controller')
            return 'exact controller-cycle snapshot',et,parts,dict(
                samples=len(et),first_s=float(et[0]),last_s=float(et[-1]),
                max_abs_closure_Nm=float(np.max(np.abs(closure))),
                max_abs_raw_closure_Nm=float(np.max(np.abs(raw_closure))))
        print(f'WARNING: {r["label"]} atomic diagnostic coverage insufficient; attempting URDF reconstruction')
    # Existing CSV contains operational wrenches. Older versions only have them
    # in JSONL. The physical mapping requires the measured q, not qref.
    w={}
    for part in PARTS:
        key=part+'_wrench'
        cols=[f'{key}_{k}' for k in 'xyz']
        if all(k in d.dtype.names for k in cols):
            w[part]=array(d,cols)
        elif part=='adaptive' and r['label']=='RIDOSC':
            w[part]=np.zeros_like(r['q'])
        else:
            a=[]
            for ts in d['elapsed_sim_s']:
                rec=logs.get(round(float(ts),9),{})
                val=field_from_diag(rec,key,list('xyz'))
                if val is None:
                    print(f'WARNING: {r["label"]} lacks {key} at {ts}; no decomposition produced')
                    return None
                a.append(val)
            w[part]=np.asarray(a)
    if r['label'] != 'RIDOSC* on':
        need(np.max(np.abs(w['adaptive']))<=1e-9,'Adaptive wrench nonzero in fixed controller')
    try:
        from cartesian_model import Robot
    except ImportError:
        print('WARNING: cartesian_model.py not importable; place script next to benchmark for URDF decomposition')
        return None
    robot=Robot(folder/'live_robot.urdf',names)
    J=[]
    for q,p in zip(r['q'],r['p_actual']):
        _,pk,j=robot.fk(q)
        need(np.linalg.norm(pk-p)<=.0021,f'{r["label"]}: FK TCP/frame mismatch; cannot reconstruct')
        J.append(j)
    J=np.asarray(J)
    parts={k:np.einsum('tij,ti->tj',J,v) for k,v in w.items()}
    parts['raw']=sum(parts[k] for k in PARTS)
    parts['commanded']=r['tau']
    parts['residual']=r['tau']-parts['raw']
    # This includes safety filtering, noncoincident samples and any mapping mismatch.
    mask=(t>=0)&(t<=4*r['T'])
    res=parts['residual'][mask]
    total=r['tau'][mask]
    rr=float(np.sqrt(np.mean(res**2))); tr=float(np.sqrt(np.mean(total**2)))
    return 'estimated: URDF J(q)^T × logged wrench',t,parts,dict(
        samples=len(t),residual_rmse_Nm=rr,
        max_abs_residual_Nm=float(np.max(abs(res))),
        relative_residual_rmse=float(rr/max(tr,1e-12)))


def metrics(r):
    # Include the exact four-side interval and no initial/terminal holds.
    t=r['t'];T=r['T']
    def calc(a,b):
        g,e=interval(t,r['error'],a,b)
        _,tau=interval(t,r['tau'],a,b)
        _,dq=interval(t,r['dq'],a,b)
        P=tau*dq; dur=b-a
        pos=TRAP(np.maximum(P,0),g,axis=0)
        neg=TRAP(np.maximum(-P,0),g,axis=0)
        j2=TRAP(tau**2,g,axis=0)
        impulse=TRAP(abs(tau),g,axis=0)
        peak=np.max(abs(tau),axis=0)
        return dict(duration_s=dur,tcp_rmse_mm=float(np.sqrt(TRAP(e**2,g)/dur)),
            tcp_max_mm=float(np.max(e)),torque_rms_Nm=np.sqrt(j2/dur).tolist(),
            torque_peak_Nm=peak.tolist(),torque_abs_integral_Nms=impulse.tolist(),
            torque_squared_integral_Nm2s=j2.tolist(),positive_work_J=pos.tolist(),
            negative_work_magnitude_J=neg.tolist(),absolute_work_J=(pos+neg).tolist(),
            net_work_J=(pos-neg).tolist(),total_torque_squared_Nm2s=float(sum(j2)),
            total_abs_torque_Nms=float(sum(impulse)),total_positive_work_J=float(sum(pos)),
            total_negative_work_magnitude_J=float(sum(neg)),total_absolute_work_J=float(sum(pos+neg)),
            total_net_work_J=float(sum(pos-neg)))
    return {'stroke':calc(0,4*T),'sides':{f'side_{i+1}':calc(i*T,(i+1)*T) for i in range(4)}}


def plot_results(runs,out,exploratory=False):
    T=runs[0]['T']; end=4*T
    def decorate(a, ylabel=None):
        if ylabel:a.set_ylabel(ylabel)
        for k in range(1,4):a.axvline(k*T,color='0.7',ls=':',lw=.8)
        a.set_xlim(0,end);a.grid(alpha=.22)
    def finish(fig,name):
        if exploratory:
            fig.text(.5,.005,'EXPLORATORY — recorded settings differ',ha='center',color='firebrick',fontsize=9)
        fig.tight_layout(rect=(0,.025 if exploratory else 0,1,.96 if fig._suptitle else 1))
        fig.savefig(out/(name+'.png'),dpi=180);fig.savefig(out/(name+'.pdf'));plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(11,9),sharex=True)
    for r in runs:
        t,v=interval(r['t'],r['tau'],0,end)
        for j in range(3):ax[j].plot(t,v[:,j],label=r['label'],color=COLORS[r['label']],lw=1)
    for j in range(3):decorate(ax[j],f'J{j+1} effort [Nm]');ax[j].legend(loc='best')
    ax[-1].set_xlabel('Stroke simulation time [s]');fig.suptitle('Final commanded joint efforts')
    finish(fig,'01_joint_torque_comparison')
    fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True)
    for r in runs:
        for i,k in enumerate(('error','condition')):
            t,v=interval(r['t'],r[k],0,end)
            ax[i].plot(t,v,label=r['label'],color=COLORS[r['label']])
    decorate(ax[0],'TCP error [mm]');decorate(ax[1],'Jacobian condition')
    ax[0].legend();ax[-1].set_xlabel('Stroke simulation time [s]')
    finish(fig,'02_tracking_comparison')
    fig,ax=plt.subplots(figsize=(7,6))
    for r in runs:
        _,p=interval(r['t'],r['p_actual'],0,end)
        ax.plot(1000*p[:,0],1000*p[:,1],label=r['label'],color=COLORS[r['label']])
    c=np.asarray(runs[0]['plan']['corners_m'])
    ax.plot(1000*c[:,0],1000*c[:,1],'k--',lw=1,label='Reference')
    ax.set(xlabel='World X [mm]',ylabel='World Y [mm]',aspect='equal');ax.legend();ax.grid(alpha=.2)
    finish(fig,'03_xy_comparison')
    fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True)
    for r in runs:
        t,tau=interval(r['t'],r['tau'],0,end)
        _,dq=interval(r['t'],r['dq'],0,end)
        P=tau*dq
        e=np.sum(abs(P),axis=1)
        cum=np.r_[0,np.cumsum((e[:-1]+e[1:])*.5*np.diff(t))]
        ax[0].plot(t,np.sum(P,axis=1),label=r['label'],color=COLORS[r['label']])
        ax[1].plot(t,cum,label=r['label'],color=COLORS[r['label']])
    decorate(ax[0],'Net mechanical power [W]');decorate(ax[1],'Cumulative absolute work [J]')
    ax[0].legend();ax[-1].set_xlabel('Stroke simulation time [s]')
    fig.suptitle('Mechanical work estimate from command × measured velocity')
    finish(fig,'04_mechanical_work')
    fig,ax=plt.subplots(2,3,figsize=(12,7))
    specs=[('torque_rms_Nm','RMS effort [Nm]'),('torque_peak_Nm','Peak effort [Nm]'),
           ('torque_squared_integral_Nm2s','Squared effort [Nm² s]'),
           ('positive_work_J','Positive work [J]'),('negative_work_magnitude_J','Negative work magnitude [J]'),
           ('absolute_work_J','Absolute work [J]')]
    x=np.arange(3);w=.8/len(runs)
    for a,(key,label) in zip(ax.ravel(),specs):
        for i,r in enumerate(runs):
            a.bar(x+(i-(len(runs)-1)/2)*w,r['metrics']['stroke'][key],w,
                  label=r['label'],color=COLORS[r['label']])
        a.set_xticks(x,['J1','J2','J3']);a.set_ylabel(label);a.grid(axis='y',alpha=.2)
    ax[0,0].legend(fontsize=8);finish(fig,'05_effort_work_metrics')
    fig,ax=plt.subplots(figsize=(8,4))
    x=np.arange(4)
    for i,r in enumerate(runs):
        ax.bar(x+(i-(len(runs)-1)/2)*w,[r['metrics']['sides'][f'side_{j+1}']['tcp_rmse_mm'] for j in range(4)],
               w,label=r['label'],color=COLORS[r['label']])
    ax.set_xticks(x,['Side 1','Side 2','Side 3','Side 4']);ax.set_ylabel('Cartesian RMSE [mm]');ax.legend();ax.grid(axis='y',alpha=.2)
    finish(fig,'06_side_tracking')
    for r in runs:
        dec=r.get('decomposition')
        if dec is None:continue
        method,t,parts,quality=dec
        fig,ax=plt.subplots(3,1,figsize=(11,9),sharex=True)
        for k in (*PARTS,'commanded'):
            for j in range(3):
                ax[j].plot(t,parts[k][:,j],label=k,color=PART_COLORS[k],lw=1,
                           linestyle='--' if k=='commanded' else '-')
        for j in range(3):decorate(ax[j],f'J{j+1} [Nm]');ax[j].legend(ncol=4,fontsize=8)
        ax[-1].set_xlabel('Stroke time [s]');fig.suptitle(r['label']+' — '+method)
        finish(fig,'07_torque_parts_'+r['label'].replace(' ','_'))
        fig,ax=plt.subplots(3,1,figsize=(11,8),sharex=True)
        for j in range(3):
            for k in ('velocity_filter','effort_clamp','residual'):
                if k in parts:ax[j].plot(t,parts[k][:,j],label=k,color=PART_COLORS[k],lw=1)
            decorate(ax[j],f'J{j+1} [Nm]');ax[j].legend()
        ax[-1].set_xlabel('Stroke time [s]')
        fig.suptitle(r['label']+' — '+('Safety corrections and arithmetic closure' if 'velocity_filter'in parts else 'Reconstruction residual (not a measured limiter torque)'))
        finish(fig,'08_torque_closure_'+r['label'].replace(' ','_'))
        g=(t>=0)&(t<=end)
        data={'stroke_time_s':t[g]}
        for k,v in parts.items():
            for j in range(3):data[f'{k}_J{j+1}_Nm']=v[g,j]
        with open(out/('torque_parts_'+r['label'].replace(' ','_')+'.csv'),'w',newline='') as f:
            wr=csv.writer(f);wr.writerow(data.keys());wr.writerows(zip(*data.values()))
    # Component-only plots remove nominal/gravity dominance on vertical scales.
    if all(r.get('decomposition') is not None for r in runs):
        fig,ax=plt.subplots(3,3,figsize=(14,9),sharex=True)
        for r in runs:
            _,t,parts,_=r['decomposition']
            for row,k in enumerate(PARTS):
                for j in range(3):ax[row,j].plot(t,parts[k][:,j],label=r['label'],color=COLORS[r['label']],lw=1)
        for row,k in enumerate(PARTS):
            for j in range(3):
                decorate(ax[row,j],k+' [Nm]' if j==0 else None)
                if row==0:ax[row,j].set_title(f'J{j+1}')
                if row==2:ax[row,j].set_xlabel('Stroke time [s]')
        ax[0,0].legend(fontsize=8);fig.suptitle('Nominal, robust and adaptive joint-torque contributions')
        finish(fig,'09_component_comparison')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--on', required=True, type=Path,
                    help='Successful RIDOSC* adaptive ON run directory')

    ap.add_argument('--off', required=True, type=Path,
                    help='Successful RIDOSC* adaptive OFF run directory')
    ap.add_argument('--ridosc',type=Path,help='Optional matched successful standalone RIDOSC run')
    ap.add_argument('--out',required=True,type=Path,help='Fresh output directory')
    ap.add_argument('--allow-mismatch',action='store_true',help='Exploratory only; label mismatched runs, no controlled comparison')
    ap.add_argument('--reconstruct',action='store_true',help='Force URDF reconstruction even if exact telemetry exists')
    a=ap.parse_args()
    runs=[read_run('RIDOSC* off',a.off),read_run('RIDOSC* on',a.on)]
    if a.ridosc:runs.append(read_run('RIDOSC',a.ridosc))
    need(len({r['folder'] for r in runs})==len(runs),'Choose distinct runs')
    need(all(abs(r['T']-runs[0]['T'])<1e-8 for r in runs),'Side duration must match even for exploratory plots')
    issues,notes=provenance(runs)
    if issues:
        print('COMPARABILITY MISMATCHES:\n  '+'\n  '.join(issues),file=sys.stderr)
        need(a.allow_mismatch,'Refusing a controlled comparison of mismatched runs')
    if notes:print('PROVENANCE LIMITATIONS:\n  '+'\n  '.join(notes))
    for r in runs:
        r['metrics']=metrics(r)
        r['decomposition']=read_decomposition(r,a.reconstruct)
    if not a.reconstruct and all(r['decomposition'] is not None for r in runs):
        exact_flags=[r['decomposition'][0].startswith('exact') for r in runs]
        if any(exact_flags) and not all(exact_flags):
            print('WARNING: mixed exact/reconstructed data; use common reconstruction basis for cross-controller component plots.')
            for r in runs:r['decomposition']=read_decomposition(r,True)
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    report=dict(comparability='EXPLORATORY_MISMATCH' if issues else 'MATCHED_RECORDED_SETTINGS',
        issues=issues,limitations=notes,
        scope='Four rectangle sides, common simulation-time interval; no approach, return, or settlement.',
        energy_warning='Commanded effort times measured joint velocity estimates mechanical work, not electrical energy, motor losses or efficiency.',
        component_warning='Reconstructed components use independent URDF Jacobian and asynchronously sampled wrench/position; residual is not necessarily a limiter. Exact snapshots are same-cycle torques.',
        runs={})
    rows=[]; joints=[]
    for r in runs:
        dec=r['decomposition']
        report['runs'][r['label']]=dict(run=str(r['folder']),metrics=r['metrics'],
            decomposition=None if dec is None else dict(method=dec[0],quality=dec[3]))
        for stage,m in [('stroke',r['metrics']['stroke']),*r['metrics']['sides'].items()]:
            rows.append(dict(controller=r['label'],stage=stage,**{k:v for k,v in m.items() if not isinstance(v,list)}))
            for j,name in enumerate(r['names']):
                joints.append(dict(controller=r['label'],stage=stage,joint=name,
                                   **{k:v[j] for k,v in m.items() if isinstance(v,list)}))
    for filename,records in [('comparison_metrics.csv',rows),('joint_metrics.csv',joints)]:
        with (out/filename).open('w',newline='') as f:
            wr=csv.DictWriter(f,fieldnames=records[0].keys());wr.writeheader();wr.writerows(records)
    off,on=(r['metrics']['stroke'] for r in runs[:2])
    keys=('tcp_rmse_mm','tcp_max_mm','total_torque_squared_Nm2s',
          'total_abs_torque_Nms','total_positive_work_J','total_absolute_work_J')
    delta={k:dict(off=off[k],on=on[k],delta=on[k]-off[k],
                  delta_pct=(100*(on[k]-off[k])/off[k] if abs(off[k])>1e-12 else None)) for k in keys}
    report['on_minus_off']=delta
    with (out/'adaptive_effect.csv').open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=('metric','off','on','delta','delta_pct'))
        wr.writeheader()
        wr.writerows(dict(metric=k,**v) for k,v in delta.items())
    (out/'comparison_summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    plot_results(runs,out,bool(issues))
    if issues:print('EXPLORATORY ONLY — differences in recorded settings; do not infer adaptive effect.')
    for r in runs:
        m=r['metrics']['stroke']
        print(f'{r["label"]}: TCP RMSE={m["tcp_rmse_mm"]:.4f} mm, peak={m["tcp_max_mm"]:.4f} mm, '
              f'squared effort={m["total_torque_squared_Nm2s"]:.6g} Nm² s, '
              f'positive work≈{m["total_positive_work_J"]:.6g} J, absolute work≈{m["total_absolute_work_J"]:.6g} J')
        if r['decomposition']:print('  ',r['decomposition'][0],r['decomposition'][3])
    print('ON minus OFF (negative = reduction, not automatically improved efficiency):')
    for k,v in delta.items():
        pct='n/a' if v['delta_pct'] is None else f'{v["delta_pct"]:+.2f}%'
        print(f'  {k}: {v["delta"]:+.6g} ({pct})')
    print('RESULTS:',out)


if __name__=='__main__':
    try:main()
    except Exception as e: print('ERROR:',e,file=sys.stderr);sys.exit(1)
