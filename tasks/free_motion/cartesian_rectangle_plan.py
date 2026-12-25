"""Plan a world XY rectangle from current 3R SMM configuration. No ROS imports."""
import csv
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from cartesian_model import Robot, Screen, read_world, digest

DIRECTIONS = {'pp': (1,1), 'pn': (1,-1), 'np': (-1,1), 'nn': (-1,-1)}
PLAN_HZ = 100.
MARGIN = .05
CONDITION = 100.
PLAN_SPEED = .25
WORLD_MARGIN = .005
SELF_MARGIN = .001
FK_TOL = 1e-6


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


def smooth(t):
    return t**3*(10+t*(-15+6*t))


def plan(robot, world, q0, out, side_x, side_y, side_time, direction,
         start_xyz=None, transit_time=20., placement='auto', search_seeds=28, seed_step=.3):
    """Sample every reference (100 Hz) with continuation IK, no shortcuts."""
    require(.05 <= side_x <= .20 and .05 <= side_y <= .20,
        'Side lengths must be 0.05..0.20 m')
    require(5 <= side_time <= 30 and 10 <= transit_time <= 60, 'Invalid duration')
    q0 = np.asarray(q0, float)
    require(q0.shape == (3,) and np.isfinite(q0).all(), 'Bad starting joints')
    scene, planes = read_world(world)
    screen = Screen(robot, scene, planes, WORLD_MARGIN, SELF_MARGIN)
    W0, home, J0 = robot.fk(q0)
    sign = np.sign(np.linalg.det(J0))
    require(sign != 0, 'Initial Jacobian singular')
    low, high = robot.lo+MARGIN, robot.hi-MARGIN
    require(np.all(q0>low) and np.all(q0<high), 'Home violates joint margin')
    anchor = home.copy() if start_xyz is None else np.asarray(start_xyz,float)
    require(anchor.shape == (3,) and np.isfinite(anchor).all(), 'Invalid starting XYZ')
    choices = list(DIRECTIONS) if direction == 'auto' else [direction]
    # Candidate anchors from reachable, well-conditioned joint seeds.
    # This avoids scanning arbitrary world points around a near-boundary home.
    # Each candidate still requires a screened home-to-anchor joint transit.
    require(1<=search_seeds<=124 and .1<=seed_step<=.6,'Invalid seed search settings')
    seeds=[]
    for i in (-2,-1,0,1,2):
      for j in (-2,-1,0,1,2):
        for k in (-2,-1,0,1,2):
          if (i,j,k)==(0,0,0):continue
          q=q0+seed_step*np.array([i,j,k])
          if np.any(q<=low) or np.any(q>=high):continue
          _,pp,J=robot.fk(q)
          c=float(np.linalg.cond(J))
          if np.linalg.det(J)*sign>0 and c<30.:
            seeds.append((q,pp,c))
    seeds.sort(key=lambda t:(t[2]+2*np.linalg.norm(t[0]-q0),np.linalg.norm(t[0]-q0)))
    if start_xyz is not None:
        anchors=[]
        for seed in [q0]+[v[0] for v in seeds]:
            fit=least_squares(lambda v:robot.fk(v)[1]-anchor,seed,
                jac=lambda v:robot.fk(v)[2],bounds=(low,high),
                xtol=1e-12,gtol=1e-12,ftol=1e-12,max_nfev=100)
            _,p,J=robot.fk(fit.x)
            if np.linalg.norm(p-anchor)<=FK_TOL and np.linalg.det(J)*sign>0 and np.linalg.cond(J)<=CONDITION:
                if not any(np.linalg.norm(fit.x-q)<1e-5 for _,q in anchors):
                    anchors.append((anchor,fit.x))
        require(anchors,'No IK solution for requested fixed world start on initial branch')
    else:
        anchors=[(home,q0)]
        if placement=='auto':
            anchors += [(pp,q) for q,pp,_ in seeds[:search_seeds]]

    report = dict(result='FAIL', joint_names=robot.names, home_q_rad=q0.tolist(),
                  home_tcp_m=home.tolist(), anchor_m=anchor.tolist(), world_sha256=digest(world),
                  sides_m=[side_x,side_y], side_duration_s=side_time, transit_duration_s=transit_time,
                  plan_hz=PLAN_HZ, condition_limit=CONDITION, joint_margin_rad=MARGIN,
                  world_margin_m=WORLD_MARGIN,self_margin_m=SELF_MARGIN,
                  max_reference_speed_rad_s=PLAN_SPEED, exclusions=screen.excluded,
                  warning='Sampled reference corridor only; no continuous swept-volume or dynamic certification.',
                  placement=placement,search_seeds=search_seeds,seed_step_rad=seed_step,transit='joint-space quintic, all TCP references from FK',candidates=[])
    target_file = Path(out)/'rectangle_plan.json'
    def screen_candidate(anchor,qanchor,label,hz):
        sx,sy = DIRECTIONS[label]
        x=np.array([sx*side_x,0,0]); y=np.array([0,sy*side_y,0])
        corners=np.array([anchor,anchor+x,anchor+x+y,anchor+y,anchor])
        legs=[]
        if np.linalg.norm(qanchor-q0)>1e-8:
            legs.append(('approach',q0,qanchor,transit_time))
        legs.extend((f'side_{i+1}',corners[i],corners[i+1],side_time) for i in range(4))
        if np.linalg.norm(qanchor-q0)>1e-8:
            legs.append(('return',qanchor,q0,transit_time))
        q=q0.copy(); t0=0.; records=[]; fail=None; max_c=0.; min_w=min_s=float('inf')
        min_margin=float('inf'); max_v=np.zeros(3); max_r=0.
        
        for stage,p0,p1,T in legs:
            transit=stage in ('approach','return')
            if stage=='return' and np.max(abs(q-qanchor))>1e-4:
                fail='Stroke did not close on initial IK branch';break
            tt=np.linspace(0,T,round(hz*T)+1)
            for k,dt in enumerate(tt):
                p=p0+(p1-p0)*smooth(dt/T)
                try:
                    old=q.copy()
                    if transit:
                        q=p.copy()
                        p=robot.fk(q)[1]
                    elif records or np.linalg.norm(p-home)>FK_TOL:
                        fit=least_squares(lambda v:robot.fk(v)[1]-p,q,
                            jac=lambda v:robot.fk(v)[2],bounds=(low,high),
                            xtol=1e-12,gtol=1e-12,ftol=1e-12,max_nfev=40)
                        q=fit.x
                        require(fit.success,'IK solver failed')
                    W,pfk,J=robot.fk(q); residual=float(np.linalg.norm(pfk-p))
                    cond=float(np.linalg.cond(J)); margin=float(np.min(np.minimum(q-robot.lo,robot.hi-q)))
                    require(residual<=FK_TOL,f'IK residual {1000*residual:.3f} mm')
                    require(np.isfinite(cond) and cond<=CONDITION and np.linalg.det(J)*sign>0,'Jacobian guard/branch')
                    require(margin>=MARGIN-1e-10,'Joint margin')
                    w,s,failures=screen.evaluate(W)
                    require(not failures,f'Collision separation not certified: {failures[:1]}')
                    if k:
                        speed=abs(q-old)/(dt-tt[k-1])
                        require(np.all(speed<=np.minimum(robot.vmax,PLAN_SPEED)+1e-9),f'Reference speed {speed.tolist()} rad/s')
                        max_v=np.maximum(max_v,speed)
                    max_c=max(max_c,cond);min_w=min(min_w,w);min_s=min(min_s,s)
                    min_margin=min(min_margin,margin);max_r=max(max_r,residual)
                    quat=Rotation.from_matrix(W['tcp'][:3,:3]).as_quat()
                    # Keep time strictly increasing at boundaries.
                    if records and k==0:continue
                    records.append((t0+dt,stage,*p,*q,*quat,cond,w,s,margin,residual))
                except Exception as e:
                    fail=f'{stage}, t={t0+dt:.3f}s: {e}';break
            if fail:break
            t0+=T
        if not fail and np.max(abs(q-q0))>1e-4:
            fail='IK loop did not return to same joint configuration'
        return fail,records,corners,t0,max_c,min_w,min_s,min_margin,max_v,max_r
    for anchor,qanchor in anchors:
      for label in choices:
        print(f'SCREEN {label}: start={np.round(anchor,5).tolist()}',flush=True)
        checks=screen_candidate(anchor,qanchor,label,2.)
        if checks[0] is None:
            checks=screen_candidate(anchor,qanchor,label,10.)
        if checks[0] is None:
            checks=screen_candidate(anchor,qanchor,label,PLAN_HZ)
        fail,records,corners,t0,max_c,min_w,min_s,min_margin,max_v,max_r=checks
        report['candidates'].append(dict(direction=label,anchor_m=anchor.tolist(),result='FAIL' if fail else 'PASS',reason=fail))
        if fail:
            print('  FAIL:',fail,flush=True)
            write_json(target_file,report)
            continue
        report.update(result='PASS',direction=label,anchor_m=anchor.tolist(),anchor_q_rad=qanchor.tolist(),corners_m=corners.tolist(),duration_s=t0,
                      planned_samples=len(records),min_world_sep_bound_m=min_w,min_self_sep_bound_m=min_s,
                      min_joint_margin_rad=min_margin,max_condition=max_c,
                      peak_reference_joint_speed_rad_s=max_v.tolist(),max_ik_residual_mm=1000*max_r)
        path=Path(out)/'rectangle_plan.csv'
        with path.open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['time_s','stage','x_m','y_m','z_m','q1_rad','q2_rad','q3_rad',
                'qx','qy','qz','qw','condition','world_sep_bound_m','self_sep_bound_m',
                'joint_margin_rad','ik_residual_m'])
            writer.writerows(records)
        report['plan_csv_sha256']=digest(path)
        write_json(target_file,report)
        print(f'SCREEN PASS: {len(records)} samples, {t0:g} sim s, max condition={max_c:.3f}, direction={label}',flush=True)
        return report,path
    raise RuntimeError('No feasible rectangle in the requested directions; see rectangle_plan.json. Do not execute.')
