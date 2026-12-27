#!/usr/bin/env python3
"""M09 v4 compliant: adaptive tangential ellipsoid stroke with normal-force regulation in Gazebo.

Default: preflight only. --execute moves. --offline-only uses no ROS.
Dependencies: successful massage_stationary_force_regulator.py (M08), M06 and M04 modules.
Adaptive outer normal-offset loop and force-aware stroke timing; no wrench injection.
Simulation only; this is not a validated adaptive RIC or human-contact controller.
Sampled guards are not an emergency stop; on abort pause/stop Gazebo.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import massage_trajectory_executor_v2 as m06
from massage_approach_plan import Screen, read_world
import massage_stationary_force_regulator as m08
from massage_compliant_world import verify_manifest, live_check

require = m06.require
# Fixed conservative experimental settings for this simulation benchmark.
HZ = 50.
NEAR = .003                 # m: baseline before contact
SEARCH_LOWEST = -.0015      # m: original M07 contact search floor
LOWEST = -.00265             # m: screened virtual reference floor for regulation
STEP = .00025              # m: contact search step
MAX_MEASURED_INWARD = .003  # m: supporting-plane gap floor
LATERAL_LIMIT = .003        # m: sphere center line tracking bound
# Per-run settings are configured by configure_force_limits() after CLI validation.
CONTACT_N = 1.0             # N: positive normal change required to confirm contact
TARGET_N = 5.0              # N: desired outward normal force
TANGENTIAL_FORCE_LIMIT = 10.0  # N: corrected tangential magnitude, not a force command
NORMAL_FORCE_LIMIT = 6.5    # N: corrected normal overshoot guard (target + 1.5 N)
CORRECTED_FORCE_LIMIT = math.hypot(NORMAL_FORCE_LIMIT, TANGENTIAL_FORCE_LIMIT)
FORCE_LIMIT = CORRECTED_FORCE_LIMIT + 1.0  # N: raw magnitude, includes allowed bias
SEARCH_FORCE_LIMIT = 5.0    # N: original pre-regulation force magnitude guard
SEARCH_TANGENTIAL_LIMIT = 1.5  # N: keep original limit during contact acquisition
STROKE_FORCE_TOL_N = .5
STROKE_MAX_FORCE_ERROR_N = 1.0
# Soft tracking thresholds: independent of hard force / geometry guards.
RECOVERY_FORCE_N = .5
RECOVERY_LATERAL_MM = 2.
RESUME_LATERAL_MM = 1.5
SLOW_LATERAL_MM = 1.2
RECOVERY_DWELL_S = .4
MAX_EXTRA_STROKE_S = 20.
BASELINE_TRAVEL_S = 30.
HOVER_RETURN_S = 30.
INWARD_GAIN_MAX = .00035
OUTWARD_GAIN_MAX = .00050
PEAK_NORMAL_LIMIT = NORMAL_FORCE_LIMIT
PEAK_CORRECTED_LIMIT = CORRECTED_FORCE_LIMIT
PEAK_RAW_LIMIT = FORCE_LIMIT
BASELINE_KNOTS = 5
BASELINE_REPEAT_N = .20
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
DESCENT_S = 8.
STEP_S = .6
STEP_HOLD_S = .4


def configure_force_limits(target, tangent_limit, peak_headroom=3.5):
    """Set independent, bounded force guards for the simulated contact experiment."""
    global TARGET_N, CONTACT_N, TANGENTIAL_FORCE_LIMIT, NORMAL_FORCE_LIMIT
    global CORRECTED_FORCE_LIMIT, FORCE_LIMIT
    global PEAK_NORMAL_LIMIT, PEAK_CORRECTED_LIMIT, PEAK_RAW_LIMIT
    require(np.isfinite(target) and 1.0 <= target <= 5.0,
            '--normal-force must be within 1.0..5.0 N')
    require(np.isfinite(tangent_limit) and 1.5 <= tangent_limit <= 10.0,
            '--tangential-force-limit must be within 1.5..10.0 N')
    require(np.isfinite(peak_headroom) and 1.5 <= peak_headroom <= 3.5,
            '--normal-peak-headroom must be within 1.5..3.5 N')
    TARGET_N = float(target)
    TANGENTIAL_FORCE_LIMIT = float(tangent_limit)
    # A 1 N target should not need to exceed itself to confirm contact.
    CONTACT_N = min(1.0, 0.75 * TARGET_N)
    NORMAL_FORCE_LIMIT = TARGET_N + 1.5
    # Orthogonal force components can simultaneously approach their limits.
    # The raw measurement additionally includes a bias bounded by EARLY_FORCE_LIMIT.
    CORRECTED_FORCE_LIMIT = math.hypot(NORMAL_FORCE_LIMIT, TANGENTIAL_FORCE_LIMIT)
    FORCE_LIMIT = CORRECTED_FORCE_LIMIT + EARLY_FORCE_LIMIT
    # Explicit simulation-only opt-in. The absolute normal cap never exceeds 7.5 N.
    PEAK_NORMAL_LIMIT = min(7.5, TARGET_N + float(peak_headroom))
    PEAK_CORRECTED_LIMIT = math.hypot(PEAK_NORMAL_LIMIT, TANGENTIAL_FORCE_LIMIT)
    PEAK_RAW_LIMIT = PEAK_CORRECTED_LIMIT + EARLY_FORCE_LIMIT



class PrecontactForceGuard:
    """
    Two-level simulation-only precontact force supervision.

    Isolated force transients are permitted only during
    well-separated free-space motion.

    Repeated sensor timestamps are not treated as new samples.
    """

    HARD_LIMIT_N = 2.0
    PERSISTENCE_S = 0.080
    MIN_CLEARANCE_M = 0.020

    def __init__(self):
        self.events = 0
        self.reset()

    def reset(self):
        self.last_stamp = None
        self.high_since = None
        self.first_seen = None
        self.peak = 0.0

    def check(self, mag, stamp, now, gap_m):

        # Independent instantaneous hard limit.
        require(
            mag <= self.HARD_LIMIT_N,
            f'Hard precontact force guard: {mag:.3f} N'
        )

        # Preserve the original strict guard near the surface
        # or when geometric clearance is unavailable.
        if (
            gap_m is None
            or not math.isfinite(gap_m)
            or gap_m <= self.MIN_CLEARANCE_M
        ):
            require(
                mag <= EARLY_FORCE_LIMIT,
                f'Unexpected precontact force near surface: {mag:.3f} N'
            )
            self.reset()
            return

        require(
            math.isfinite(stamp) and math.isfinite(now),
            'Invalid precontact force timestamp'
        )

        if self.last_stamp is not None:
            require(
                stamp >= self.last_stamp - 1e-9,
                'Precontact force timestamp moved backwards'
            )

            # Duplicate sample: do not advance persistence
            # using a repeated sensor measurement.
            if stamp <= self.last_stamp + 1e-9:
                if self.high_since is not None:
                    require(
                        now - self.first_seen < self.PERSISTENCE_S,
                        'Precontact force excursion unresolved: '
                        'waiting for fresh sensor feedback'
                    )
                return

        self.last_stamp = stamp

        # Force has returned to the acceptable region.
        if mag <= EARLY_FORCE_LIMIT:
            if self.high_since is not None:
                print(
                    f'PRECONTACT TRANSIENT CLEARED: '
                    f'peak={self.peak:.3f} N, '
                    f'events={self.events}',
                    flush=True
                )

            self.high_since = None
            self.first_seen = None
            self.peak = 0.0
            return

        # First above-threshold sample.
        if self.high_since is None:
            self.high_since = stamp
            self.first_seen = now
            self.peak = mag
            self.events += 1

            print(
                f'PRECONTACT TRANSIENT: '
                f'force={mag:.3f} N, '
                f'gap={1000.0 * gap_m:.1f} mm',
                flush=True
            )
            return

        # Persistent abnormal force.
        self.peak = max(self.peak, mag)

        duration = stamp - self.high_since

        require(
            duration < self.PERSISTENCE_S,
            f'Persistent precontact force: '
            f'{mag:.3f} N for {1000.0 * duration:.1f} ms'
        )


def check_force(
    F, baseline, n, free_force,
    regulation_enabled, stroke_enabled=False,
    precontact_guard=None,
    force_stamp=None,
    now=None,
    center_gap_m=None
):
    """Independent raw, corrected normal, tangential and combined-force guards."""
    F = np.asarray(F, dtype=float)
    require(F.shape == (3,) and np.isfinite(F).all(), 'Invalid force feedback')
    peak = regulation_enabled and stroke_enabled and not free_force
    normal_limit = PEAK_NORMAL_LIMIT if peak else NORMAL_FORCE_LIMIT
    raw_limit = (PEAK_RAW_LIMIT if peak else FORCE_LIMIT) if regulation_enabled else SEARCH_FORCE_LIMIT
    mag = float(np.linalg.norm(F))
    require(mag <= raw_limit, f'Absolute force guard: {mag:.3f} N > {raw_limit:.3f} N')
    if free_force:
        if precontact_guard is None:
            require(
                mag <= EARLY_FORCE_LIMIT,
                f'Unexpected precontact force: {mag:.3f} N'
            )
        else:
            precontact_guard.check(
                mag,
                force_stamp,
                now,
                center_gap_m
            )
    elif precontact_guard is not None:
        precontact_guard.reset()
    if baseline is not None and not free_force:
        dF = F - baseline
        require(np.isfinite(dF).all(), 'Nonfinite baseline-corrected force')
        fn = float(n @ dF)
        ft = float(np.linalg.norm(dF - fn*n))
        ft_limit = TANGENTIAL_FORCE_LIMIT if regulation_enabled else SEARCH_TANGENTIAL_LIMIT
        combined_limit = (PEAK_CORRECTED_LIMIT if peak else CORRECTED_FORCE_LIMIT) if regulation_enabled else SEARCH_FORCE_LIMIT
        require(fn <= normal_limit, f'Normal force overshoot guard: {fn:.3f} N > {normal_limit:.3f} N')
        require(fn > -CONTACT_N, f'Unexpected inward normal force {fn:.3f} N; check sensor sign')
        require(ft <= ft_limit, f'Tangential force guard: {ft:.3f} N > {ft_limit:.3f} N')
        require(np.linalg.norm(dF) <= combined_limit + 1e-9,
                f'Baseline-corrected force magnitude guard: {np.linalg.norm(dF):.3f} N > {combined_limit:.3f} N')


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
        self.phase = "acquire"
        self.gain = FORCE_GAIN_M_NS
        self.raw_relief = False

    def begin_phase(self, phase, now):
        self.phase = phase
        self.start = now
        self.initial_target = TARGET_N
        self.target = TARGET_N
        self.done = False
        self.good_since = None
        self.good_stamps.clear()
        self.floor_since = None
        self.loss_since = None
        self.gain = FORCE_GAIN_M_NS
        self.raw_relief = False

    def update(self, fn, stamp, now):
        require(np.isfinite([fn, stamp, now]).all(), 'Nonfinite regulator input')
        self.target = min(TARGET_N, self.initial_target+RAMP_RATE_N_S*(now-self.start))
        self.velocity = 0.
        self.raw_relief = False
        require(stamp >= self.last_stamp-1e-9, 'Force stamp moved backwards')
        if stamp <= self.last_stamp+1e-9:
            return self.h       # Do not integrate duplicated feedback
        dt = stamp-self.last_stamp
        require(dt <= .10+1e-9, 'Force sample interval exceeded 100 ms')
        self.last_stamp = stamp
        self.filtered += -np.expm1(-dt/FORCE_FILTER_S)*(fn-self.filtered)
        error = self.filtered-self.target
        self.gain = FORCE_GAIN_M_NS
        self.raw_relief = False
        if self.phase == "stroke":
            # Bounded asymmetric gain scheduling; faster unloading than loading.
            ceiling = OUTWARD_GAIN_MAX if error >= 0 else INWARD_GAIN_MAX
            self.gain += (ceiling-FORCE_GAIN_M_NS)*min(1., abs(error)/RECOVERY_FORCE_N)
        rate = float(np.clip(self.gain*error, -MAX_HDOT, MAX_HDOT))
        if self.phase == "stroke":
            # Raw spike relief overrides delayed filtered feedback, never the hard guard.
            if fn > self.target+RECOVERY_FORCE_N:
                rate = MAX_HDOT
                self.raw_relief = True
            elif fn > self.target+FORCE_TOL_N:
                rate = max(0.,rate)
            # Do not keep integrating inward if contact has actually disappeared.
            if fn < .3:
                rate = max(0.,rate)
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
        # Stroke tracking timeout belongs to the outer supervisor. Contact loss
        # and reference-floor timeouts above remain independent and unchanged.
        if self.phase != "stroke" and now-self.start >= REGULATION_TIMEOUT_S and not self.done:
            self.stop_reason = 'Stationary force regulation timed out' 
        return self.h


class StrokeSupervisor:
    """Bounded force-aware virtual time. Never relax hard guards.

    Slow in the warning band, pause at a soft limit, resume only after
    a continuous in-band dwell with fresh force samples. Time is simulation time.
    """
    def __init__(self, duration, recovery_timeout, now, stamp):
        self.duration = float(duration)
        self.timeout = float(recovery_timeout)
        self.start = self.last_time = float(now)
        self.last_stamp = float(stamp)
        self.phase_time = 0.
        self.scale = 1.
        self.state = 'TRACK'
        self.recovery_since = None
        self.good_since = None
        self.good_count = 0
        self.events = []
        self.stop_reason = None
        self.elapsed = 0.
        self.paused_s = 0.

    @property
    def progress(self):
        return smooth(self.phase_time/self.duration)

    def update(self, fn, filtered, lateral_mm, ft, stamp, now):
        require(np.isfinite([fn,filtered,lateral_mm,ft,stamp,now]).all(),'Nonfinite stroke feedback')
        dt = float(now-self.last_time)
        require(0. <= dt <= .100001,'Invalid stroke supervisor tick')
        self.last_time = float(now)
        self.elapsed = float(now-self.start)
        require(stamp >= self.last_stamp-1e-9,'Stroke force stamp moved backwards')
        new_force = stamp > self.last_stamp+1e-9
        if new_force:
            self.last_stamp = float(stamp)
        error = max(abs(fn-TARGET_N),abs(filtered-TARGET_N))
        soft = []
        if error > RECOVERY_FORCE_N: soft.append('normal force error')
        if lateral_mm > RECOVERY_LATERAL_MM: soft.append('lateral tracking error')
        if ft > .8*TANGENTIAL_FORCE_LIMIT: soft.append('tangential force')
        if soft and self.state != 'RECOVER':
            self.state = 'RECOVER'
            self.recovery_since = float(now)
            self.good_since = None
            self.good_count = 0
            self.events.append(dict(start_s=self.elapsed,progress=self.progress,reason=', '.join(soft)))
        if self.state == 'RECOVER':
            self.scale = 0.
            self.paused_s += dt
            good = (error <= FORCE_TOL_N and lateral_mm <= RESUME_LATERAL_MM
                    and ft <= .65*TANGENTIAL_FORCE_LIMIT)
            if good:
                if new_force:
                    if self.good_since is None: self.good_since = float(now)
                    self.good_count += 1
                if (self.good_since is not None and now-self.good_since >= RECOVERY_DWELL_S
                        and self.good_count >= int(HZ*RECOVERY_DWELL_S*.8) and new_force):
                    self.events[-1].update(end_s=self.elapsed,outcome='resumed')
                    self.state = 'TRACK'
                    self.recovery_since = None
                    self.good_since = None
                    self.good_count = 0
            else:
                self.good_since = None
                self.good_count = 0
            if self.recovery_since is not None and now-self.recovery_since >= self.timeout:
                self.stop_reason = 'Adaptive recovery timeout: '+self.events[-1]['reason']
                self.events[-1].update(end_s=self.elapsed,outcome='timeout')
        else:
            # Progress is monotone and never faster than the screened nominal path.
            force_warning = np.clip((error-FORCE_TOL_N)/(RECOVERY_FORCE_N-FORCE_TOL_N),0.,1.)
            lateral_warning = np.clip((lateral_mm-SLOW_LATERAL_MM)/(RECOVERY_LATERAL_MM-SLOW_LATERAL_MM),0.,1.)
            tangent_warning = np.clip((ft/TANGENTIAL_FORCE_LIMIT-.5)/.3,0.,1.)
            desired = 1.-.75*float(max(force_warning,lateral_warning,tangent_warning))
            # Immediately decelerate when tracking deteriorates.
            # Gradually accelerate when tracking is satisfactory.
            self.scale = min(desired, self.scale + dt)

            # The latest sufficiently fresh force measurement can be
            # reused by consecutive trajectory execution cycles.
            #
            # Do not reset the speed scale on duplicate timestamps.
            # Measurement freshness is enforced by snapshot().
            # The normal regulator still integrates only distinct
            # force samples.

            self.state = 'SLOW' if self.scale < .999 else 'TRACK'

            self.phase_time = min(
                self.duration,
                self.phase_time + self.scale * dt
            )
            if self.elapsed-self.phase_time >= MAX_EXTRA_STROKE_S:
                self.stop_reason = 'Total adaptive stroke time budget exhausted'
            return self.progress

    def summary(self):
        return dict(elapsed_s=self.elapsed,virtual_elapsed_s=self.phase_time,
                    recovery_pause_s=self.paused_s,extra_s=max(0.,self.elapsed-self.phase_time),
                    recovery_events=self.events,state=self.state,stop_reason=self.stop_reason)


def by_name(report, filename):
    paths = [Path(p) for p in report['input_sha256'] if Path(p).name == filename]
    require(len(paths) == 1, f'Missing/ambiguous screened {filename}')
    return paths[0]


class Corridor:
    """Regular sampled surface-coordinate/normal-offset IK grid.

    Bilinear interpolation remains on the selected branch; interior checks are
    sampled, and every issued reference is additionally checked at runtime.
    """
    def __init__(self,a,base,normal):
        report,robot,_,data,home,home_p,sign=base
        p0,n0,_,_,info=normal
        scene,planes=read_world(a.sdf)
        self.robot=robot;self.sign=sign
        self.screen=Screen(robot,scene,planes,report['world_margin_m'],report['self_margin_m'])
        ell=next(x for x in scene if x.name.startswith('human_back_target::back_surface:'))
        self.T=ell.T;self.radii=ell.dims;self.hover=info['hover_gap_m']
        path=by_name(report,'contact.csv')
        raw=np.atleast_1d(np.genfromtxt(path,delimiter=',',names=True))
        t=raw['time_s'];P=np.column_stack([raw[f'surface_{k}_m'] for k in 'xyz'])
        N=np.column_stack([raw[f'normal_{k}'] for k in 'xyz'])
        require(np.isfinite(np.c_[t,P,N]).all() and len(t)>=2 and abs(t[0])<1e-8 and np.all(np.diff(t)>0),
                'Invalid contact path samples')
        loc=(P-self.T[:3,3])@self.T[:3,:3]
        self.xy0=loc[0,:2];self.dxy=loc[-1,:2]-self.xy0
        require(np.linalg.norm(self.dxy)>1e-6 and np.all(loc[:,2]>0),'Expected nonzero upper ellipsoid stroke')
        u=(loc[:,:2]-self.xy0)@self.dxy/(self.dxy@self.dxy)
        require(np.all(np.diff(u)>=-1e-8) and np.allclose(loc[:,:2],self.xy0+u[:,None]*self.dxy,atol=1e-8,rtol=0),
                'Expected monotonic straight local XY path')
        for ui,pi,ni in zip(u,P,N):
            pp,nn=self.surface(ui)
            require(np.linalg.norm(pi-pp)<=1e-7 and np.linalg.norm(ni-nn)<=1e-7,'Path surface/normal mismatch')
        require(np.linalg.norm(P[0]-p0)<1e-8 and np.linalg.norm(N[0]-n0)<1e-8,'Contact path start mismatch')
        self.length=float(np.sum(np.linalg.norm(np.diff(P,axis=0),axis=1)))
        # <= about 1 mm surface spacing and <=0.5 mm offset spacing.
        self.us=np.linspace(0,1,max(101,int(np.ceil(self.length/.001))+1))
        self.hs=np.unique(np.r_[np.linspace(LOWEST,NEAR,int(np.ceil((NEAR-LOWEST)/.00025))+1),
                                np.linspace(NEAR,self.hover,int(np.ceil((self.hover-NEAR)/.0005))+1),0.])
        self.hs.sort()
        self.q=np.empty((len(self.us),len(self.hs),3))
        self.stats=dict(min_world=float('inf'),min_self=float('inf'),min_margin=float('inf'),max_condition=0.,max_residual=0.,samples=0)
        # Work from hover inward at every u. Reuse neighbouring branch seed.
        print(f'M09: screening {len(self.us)} x {len(self.hs)} corridor grid, including off-contact release',flush=True)
        for i,ui in enumerate(self.us):
            q=data['approach']['q'][-1].copy() if i==0 else self.q[i-1,-1].copy()
            for j in range(len(self.hs)-1,-1,-1):
                h=self.hs[j];goal=self.center(ui,h)
                fit=least_squares(lambda x:robot.fk(x)[2]-goal,q,jac=lambda x:robot.fk(x)[4],
                    bounds=(robot.lo+.05,robot.hi-.05),xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=100)
                require(fit.success,'Corridor IK failed')
                q=fit.x;self.q[i,j]=q
                self.check(q,ui,h,True,1e-6)
            if i%20==0:print(f'  corridor grid {i+1}/{len(self.us)}',flush=True)
        require(np.linalg.norm(self.q[0,-1]-data['approach']['q'][-1])<1e-6,'Approach/corridor branch mismatch')
        require(np.linalg.norm(self.q[-1,-1]-data['hover']['q'][-1])<1e-6,'Hover endpoint branch mismatch')
        # Grid-cell midpoints: test actual interpolation, not another IK solution.
        for i in range(len(self.us)-1):
            ui=(self.us[i]+self.us[i+1])/2
            for j in range(len(self.hs)-1):
                h=(self.hs[j]+self.hs[j+1])/2
                self.check(self.at(ui,h),ui,h,True,2.5e-5)
        # Independent sampled free-space rows at NEAR and hover, with no tool exemption.
        for ui in np.sort(np.r_[self.us,(self.us[1:]+self.us[:-1])/2]):
            # At NEAR intentionally only 3 mm sphere clearance, not 5 mm.
            # All other pairs still require 5 mm; check the sphere's certified
            # supporting-plane clearance independently of the exemption.
            q=self.at(ui,NEAR);self.check(q,ui,NEAR,True,2.5e-5)
            p,n=self.surface(ui);c=robot.fk(q)[2]
            require(float(n@(c-p))-robot.radius>=.0029,'Precontact scan sphere clearance failed')
            self.check(self.at(ui,self.hover),ui,self.hover,False,2.5e-5)
        du=np.max(abs(np.diff(self.q,axis=0)/np.diff(self.us)[:,None,None]),axis=(0,1))
        dh=np.max(abs(np.diff(self.q,axis=1)/np.diff(self.hs)[None,:,None]),axis=(0,1))
        ref_speed=du*1.875/a.stroke_duration+dh*MAX_HDOT
        normal_speed=dh*1.875*max((self.hover-NEAR)/DESCENT_S,(NEAR-LOWEST)/RETRACT_S,STEP/STEP_S)
        require(np.all(np.maximum(ref_speed,normal_speed)<=np.minimum(robot.vmax,.25)),'Corridor reference speed guard')
        info.update(stroke_length_m=self.length,stroke_duration_s=a.stroke_duration,
                    surface_end_m=P[-1].tolist(),corridor_u_samples=len(self.us),corridor_h_samples=len(self.hs),
                    corridor_checked_samples=self.stats['samples'],corridor_min_world_sep_bound_m=self.stats['min_world'],
                    corridor_min_self_sep_bound_m=self.stats['min_self'],corridor_min_joint_margin_rad=self.stats['min_margin'],
                    corridor_max_condition=self.stats['max_condition'],corridor_max_center_residual_mm=1000*self.stats['max_residual'],
                    corridor_peak_reference_joint_speed_bound_rad_s=np.maximum(ref_speed,normal_speed).tolist(),
                    contact_input_sha256=m06.digest(path))
        print('M09 CORRIDOR OFFLINE PASS:',json.dumps(info,indent=2),flush=True)

    def surface(self,u):
        x,y=self.xy0+float(u)*self.dxy
        z=self.radii[2]*np.sqrt(max(0.,1-(x/self.radii[0])**2-(y/self.radii[1])**2))
        v=np.array([x,y,z]);n=v/self.radii**2;n/=np.linalg.norm(n)
        return self.T[:3,:3]@v+self.T[:3,3],self.T[:3,:3]@n

    def center(self,u,h):
        p,n=self.surface(u);return p+(self.robot.radius+h)*n

    def at(self,u,h):
        require(-1e-10<=u<=1+1e-10 and LOWEST-1e-10<=h<=self.hover+1e-10,'Reference outside screened corridor')
        i=int(np.clip(np.searchsorted(self.us,u,side='right')-1,0,len(self.us)-2))
        j=int(np.clip(np.searchsorted(self.hs,h,side='right')-1,0,len(self.hs)-2))
        x=np.clip((u-self.us[i])/(self.us[i+1]-self.us[i]),0,1)
        y=np.clip((h-self.hs[j])/(self.hs[j+1]-self.hs[j]),0,1)
        return ((1-x)*((1-y)*self.q[i,j]+y*self.q[i,j+1])+x*((1-y)*self.q[i+1,j]+y*self.q[i+1,j+1]))

    def check(self,q,u,h,contact,tol):
        W,p,c,J,Jc=self.robot.fk(q)
        residual=float(np.linalg.norm(c-self.center(u,h)))
        margin=float(np.min(np.minimum(q-self.robot.lo,self.robot.hi-q)))
        k=float(max(np.linalg.cond(J),np.linalg.cond(Jc)))
        w,sg,fail=self.screen.evaluate(W,allow_tool_contact=contact)
        require(residual<=tol and np.linalg.det(J)*self.sign>0 and k<=100 and margin>=.05 and not fail,
                f'Corridor guard at u={u:.4f}, h={1000*h:.3f} mm, residual={1000*residual:.4f} mm: {fail[:1]}')
        self.stats['min_world']=min(self.stats['min_world'],w)
        self.stats['min_self']=min(self.stats['min_self'],sg)
        self.stats['min_margin']=min(self.stats['min_margin'],margin)
        self.stats['max_condition']=max(self.stats['max_condition'],k)
        self.stats['max_residual']=max(self.stats['max_residual'],residual)
        self.stats['samples']+=1


def load(a):
    base,normal=m08.load(a)
    report,_,_,data,home,_,_=base
    if getattr(a,'start_mode','home')=='hover':
        require(np.allclose(data['approach']['q'],home,atol=1e-8,rtol=0.)
                and np.allclose(data['hover']['q'][0],home,atol=1e-8,rtol=0.),
                'Hover start requested but the screened approach is not stationary at hover')
    normal[-1]['start_mode']=getattr(a,'start_mode','home')
    normal[-1]['executed_approach_duration_s']=(
        0. if getattr(a,'start_mode','home')=='hover' else float(data['approach']['t'][-1]))
    corridor=Corridor(a,base,normal)
    return base,normal,corridor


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
    ax[1].axhline(TARGET_N,color='k',ls=':',label=f'{TARGET_N:g} N target')
    ax[1].plot(t,d['normal_force_limit_N'],color='tab:red',ls=':',label='Normal force guard')
    ax[1].set_ylabel('Normal force [N]')
    ax[2].plot(t,d['force_error_N'],label='Reference - corrected force')
    ax[2].axhspan(-STROKE_FORCE_TOL_N,STROKE_FORCE_TOL_N,color='green',alpha=.12,label='Stroke tolerance')
    ax[2].axhline(FORCE_TOL_N,color='gray',ls=':',label='Hold tolerance');ax[2].axhline(-FORCE_TOL_N,color='gray',ls=':')
    ax[2].set_ylabel('Force error [N]')
    for k in 'xyz':ax[3].plot(t,d[f'force_{k}_N'],label=f'F{k}')
    ax[3].set_ylabel('World force [N]')
    ax[4].plot(t,d['error_mm'],label='TCP error');ax[4].plot(t,d['tangential_error_mm'],label='Sphere-center tangential error');ax[4].set_ylabel('Error [mm]')
    for j in range(1,4):ax[5].plot(t,d[f'tau{j}_Nm'],label=f'J{j}')
    ax[5].set_ylabel('Command torque [Nm]');ax[5].set_xlabel('Simulation time [s]')
    for a in ax:a.grid(alpha=.3);a.legend(fontsize=8,loc='best')
    # Mark stage boundaries without stacking unreadable text for each search step.
    stage=d['stage'];idx=np.flatnonzero(stage[1:]!=stage[:-1])+1
    for a in ax:
        for i in idx:a.axvline(t[i],color='gray',alpha=.15,linewidth=.7)
    fig.tight_layout();fig.savefig(path.with_name('m09_trajectory_force.png'),dpi=160);plt.close(fig)
    st=d[d['stage']=='stroke']
    if len(st):
        t=st['elapsed_sim_s']-st['elapsed_sim_s'][0]
        fig,ax=plt.subplots(6,1,figsize=(10,16))
        # Local tangent-plane projected contact point is a kinematic proxy, not a measured contact location.
        ax[0].plot(1000*st['surface_x_m'],1000*st['surface_y_m'],'--',label='Desired surface path')
        ax[0].plot(1000*st['projected_surface_x_m'],1000*st['projected_surface_y_m'],label='Projected measured center')
        ax[0].set_xlabel('World X [mm]');ax[0].set_ylabel('World Y [mm]');ax[0].axis('equal')
        for k in 'xyz':
            ax[1].plot(t,1000*st[f'center_{k}_m'],label=f'{k} measured')
            ax[1].plot(t,1000*st[f'center_ref_{k}_m'],'--',label=f'{k} reference')
        ax[1].set_ylabel('Sphere center [mm]')
        ax[2].plot(t,st['tangential_error_mm'],label='Tangential error')
        ax[2].plot(t,st['center_normal_tracking_error_mm'],label='Normal displacement tracking error')
        ax[2].axhline(1000*LATERAL_LIMIT,color='red',ls=':',label='Tangential guard')
        ax[2].set_ylabel('Error [mm]');ax[2].set_xlabel('Stroke simulation time [s]')
        ax[3].plot(t,st['delta_normal_N'],label='Corrected normal force')
        ax[3].plot(t,st['tangential_force_N'],label='Corrected tangential force')
        ax[3].plot(t,st['corrected_force_norm_N'],label='Corrected force magnitude')
        ax[3].axhline(TARGET_N,color='k',ls='--',label='Normal target')
        ax[3].axhline(TANGENTIAL_FORCE_LIMIT,color='tab:red',ls=':',label='Tangential force guard')
        ax[3].plot(t,st['normal_force_limit_N'],color='tab:orange',ls=':',label='Normal peak guard')
        ax[3].set_ylabel('Force [N]');ax[3].set_xlabel('Stroke simulation time [s]')
        ax[4].plot(t,st['stroke_speed_scale'],label='Speed scale',color='tab:blue')
        ax[4].plot(t,st['stroke_progress'],label='Path progress',color='tab:green')
        ax[4].fill_between(t,0,1,where=st['adaptive_state']=='RECOVER',color='tab:orange',alpha=.15,label='Recovery')
        ax[4].set_ylabel('Fraction');ax[4].set_xlabel('Stroke simulation time [s]')
        ax[4].set_ylim(-.05,1.05)
        ax[5].plot(t,1000*st['normal_gain_m_per_N_s'],label='Normal gain')
        ax[5].set_ylabel('Gain [mm/(N s)]');ax[5].set_xlabel('Stroke simulation time [s]')
        rhs=ax[5].twinx()
        rhs.plot(t,st['normal_reference_speed_mm_s'],color='tab:orange',label='Normal reference speed')
        rhs.set_ylabel('Normal speed [mm/s]')
        rhs.legend(fontsize=8,loc='upper right')
        for a in ax:a.grid(alpha=.3);a.legend(fontsize=8,loc='best')
        fig.tight_layout();fig.savefig(path.with_name('m09_stroke_tracking.png'),dpi=160);plt.close(fig)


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

    base,normal,corridor=plan
    report,robot,screen,data,home,home_p,sign=base
    p0,n,hs,qs,info=normal
    joints={j.attrib['name']:j for j in ET.parse(a.urdf).getroot().findall('joint')}
    ratings=np.array([float(joints[name].find('limit').attrib['effort']) for name in robot.names])
    require(np.isfinite(ratings).all() and np.all(ratings>0),'Invalid URDF effort limits')
    torque_limit=np.minimum(TORQUE_LIMIT_NM,ratings)
    ns='/smm_cartesian_controller';command=ns+'/desired_cartesian_state';names=robot.names
    a.out.mkdir(parents=True,exist_ok=True)
    summary=a.out/'m09_summary.json'; csvpath=a.out/'m09_tracking.csv'
    require(not summary.exists() and not csvpath.exists(),'Choose a fresh --out directory')
    rclpy.init(args=[]);node=Node('massage_trajectory_force_regulator')
    states={};received={};sim=[None];last_clock_wall=[time.monotonic()];clock_error=[False]
    pub=None;sent=False;rows=[];logfile=None;writer=None;baseline=None;start=None
    # Optional, read-only stream carrying the actual force feedback used by M09
    # (after gravity compensation and local bias subtraction). Original stamp.
    # Do NOT publish commands on this topic or feed it back into the controller.
    viz_pub=(node.create_publisher(WrenchStamped,'/massage/visualization/contact_wrench',
                                    qos_profile_sensor_data)
             if getattr(a,'visualize_contact_force',False) and a.execute else None)
    last_viz_stamp=None
    start_mode=getattr(a,'start_mode','home')
    regulation_enabled=False;regulation_pass=False;regulation_reason=None
    progress=0.;last_progress=0.;bias_us=None;bias_values=None;stroke_pass=False;stroke_reason=None
    supervisor=None;stroke_enabled=False
    result='ABORT';reason='Not completed';last_tick=None;last_q=None;last_h=None;event=None
    metadata=dict(result='RUNNING',script_version='M09-v4-compliant',execute=a.execute,offline_plan=info,
                  compliant_environment=a.compliant_manifest,
                  start_mode=start_mode,spawn_q_rad=home.tolist(),
                  force_visualization=dict(enabled=viz_pub is not None,
                      topic='/massage/visualization/contact_wrench',
                      convention='environment-on-tool, world, baseline-corrected, original sensor stamp',
                      scope='confirmed contact regulation/hold/stroke only'),
                  planned_urdf_sha256=m06.digest(a.urdf),sdf_sha256=m06.digest(a.sdf),
                  approach_plan_sha256=m06.digest(a.plan_dir/'approach_plan.json'),
                  force_regulator=dict(target_N=TARGET_N,tolerance_N=FORCE_TOL_N,hold_s=HOLD_S,
                                     ramp_rate_N_s=RAMP_RATE_N_S,gain_m_per_N_s=FORCE_GAIN_M_NS,
                                     filter_time_constant_s=FORCE_FILTER_S,max_normal_speed_m_s=MAX_HDOT,
                                     reference_floor_m=LOWEST,timeout_s=REGULATION_TIMEOUT_S),
                  stroke=dict(duration_s=a.stroke_duration,force_tolerance_N=STROKE_FORCE_TOL_N,
                              adaptive=True,recovery_timeout_s=a.recovery_timeout,
                              max_extra_stroke_s=MAX_EXTRA_STROKE_S,soft_force_error_N=RECOVERY_FORCE_N,
                              soft_lateral_mm=RECOVERY_LATERAL_MM,resume_lateral_mm=RESUME_LATERAL_MM,
                              resume_dwell_s=RECOVERY_DWELL_S,baseline_travel_s=BASELINE_TRAVEL_S,
                              hover_return_s=HOVER_RETURN_S,inward_gain_max=INWARD_GAIN_MAX,outward_gain_max=OUTWARD_GAIN_MAX,
                              baseline_knots=BASELINE_KNOTS,success_min_fraction_in_band=.95,
                              success_rmse_N=.5,success_max_abs_error_N=1.0),
                  guards=dict(force_N=FORCE_LIMIT,raw_force_N=FORCE_LIMIT,
                              corrected_force_N=CORRECTED_FORCE_LIMIT,normal_force_N=NORMAL_FORCE_LIMIT,
                              tangential_force_N=TANGENTIAL_FORCE_LIMIT,
                              stroke_peak_normal_N=PEAK_NORMAL_LIMIT,stroke_peak_corrected_N=PEAK_CORRECTED_LIMIT,
                              stroke_peak_raw_N=PEAK_RAW_LIMIT,
                              search_force_N=SEARCH_FORCE_LIMIT,search_tangential_force_N=SEARCH_TANGENTIAL_LIMIT,
                              torque_limit_Nm=torque_limit.tolist(),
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

    def telemetry_error():
        # Check message reception freshness.
        for k in ('p','joint','condition','tau','force'):
            if not fresh(k):
                return f'Missing/stale {k} telemetry'

        # Check the actual measurement timestamps.
        for k in ('p','joint','force','tau'):
            stamp = states[k].header.stamp
            st = stamp.sec + stamp.nanosec * 1e-9
            age = sim[0] - st

            if k == 'tau' and not (-.05 <= age <= a.feedback_timeout_s):
                if not (-.05 <= time.time()-st <= 2.):
                    return 'Invalid/stale torque wall stamp'

            elif not (-.05 <= age <= (.10 if k == 'force' else a.feedback_timeout_s)):
                return f'Invalid/stale {k} stamp: {age:.3f}s'

        return None

    def snapshot(contact=False,free_force=True):
        issue = telemetry_error()
        require(issue is None, issue)

        for k in ('p','force'):
            require(
                states[k].header.frame_id == 'world',
                f'Unexpected {k} frame'
            )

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
            if free_force:require(g>=.0005,'Unexpected proximity on free-space normal path')
            require(g>=-MAX_MEASURED_INWARD and lateral<=LATERAL_LIMIT,
                    f'Contact geometry guard: gap={1000*g:.3f} mm, lateral={1000*lateral:.3f} mm')
        return dict(p=p,q=q,dq=dq,tau=tau,F=F,cond=cond,g=g,lateral=lateral,world=world,selfgap=selfgap,
                    free_force=free_force,force_stamp=states['force'].header.stamp.sec+1e-9*states['force'].header.stamp.nanosec)

    precontact_guard = PrecontactForceGuard()

    def force_guards(s):
        check_force(
            s['F'],
            baseline,
            n,
            s['free_force'],
            regulation_enabled,
            stroke_enabled,
            precontact_guard=precontact_guard,
            force_stamp=s['force_stamp'],
            now=sim[0],
            center_gap_m=s.get('g')
        )

    def wait_stationary_home(expected_publishers):
        # This function is permitted only before task commands.
        require(not sent, 'Startup synchronization after command publication')

        deadline = time.monotonic() + a.wall_startup_s
        begin = None
        last_check = None
        last_report = 0.
        issue = 'Waiting for feedback'

        print(
            'Waiting for timestamp-valid stationary feedback...',
            flush=True
        )

        while True:
            require(
                time.monotonic() < deadline,
                f'Startup synchronization timed out: {issue}'
            )

            spin()
            issue = telemetry_error()

            # Restart stationary validation if feedback is stale.
            if issue is not None:
                begin = None
                last_check = None

                if time.monotonic() - last_report >= 2.:
                    print(f'STARTUP WAIT: {issue}', flush=True)
                    last_report = time.monotonic()

                continue

            now = sim[0]

            if last_check is not None and now-last_check < 1/HZ-1e-8:
                continue

            # Restart the stationary window after a timing gap.
            if last_check is None or now-last_check > .10:
                begin = now

            require(
                node.count_publishers(command) == expected_publishers,
                'Unexpected Cartesian reference publisher during startup'
            )

            # Preserve all existing geometric and force guards.
            s = snapshot()
            force_guards(s)

            require(
                np.max(abs(s['q']-home)) <= .001
                and np.linalg.norm(s['p']-home_p) <= .001
                and np.max(abs(s['dq'])) <= .01,
                'Robot not settled at M05 home; restart Gazebo'
            )

            last_check = now
            issue = 'Waiting for continuous 0.5 sim s of valid feedback'

            if now-begin >= .5:
                print('STARTUP TELEMETRY PASS', flush=True)
                return s

    def publish_contact_visualization(s,dF):
        # A distinct original sensor sample, already checked by the controller
        # supervisor. Do not retain a misleading contact arrow outside contact.
        nonlocal viz_pub,last_viz_stamp
        if viz_pub is None or s['force_stamp']==last_viz_stamp:
            return
        try:
            msg=WrenchStamped()
            msg.header=states['force'].header
            msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z=map(float,dF)
            viz_pub.publish(msg)
            last_viz_stamp=s['force_stamp']
        except Exception as exc:
            # Visualizations are not required for motion; do not make a
            # read-only diagnostic publisher part of the task safety chain.
            print(f'CONTACT VISUALIZATION DISABLED: {exc}',flush=True)
            node.destroy_publisher(viz_pub)
            viz_pub=None

    def next_tick():
        nonlocal last_tick
        if last_tick is None:last_tick=sim[0]-1/HZ
        while sim[0]-last_tick<1/HZ-1e-8:spin()
        require(sim[0]-last_tick<=.10,'Simulation command loop missed timing budget')
        last_tick=sim[0];return last_tick

    def set_progress(u):
        nonlocal progress,p0,n,baseline
        progress=float(np.clip(u,0.,1.));p0,n=corridor.surface(progress)
        if bias_us is not None:
            baseline=np.array([np.interp(progress,bias_us,bias_values[:,j]) for j in range(3)])

    def q_at(h):
        return corridor.at(progress,h)

    def publish(q,h):
        nonlocal sent,last_q,last_h,last_progress
        W,p,_,_,_=robot.fk(q);quat=Rotation.from_matrix(W['tcp'][:3,:3]).as_quat()
        msg=PoseStamped();msg.header.stamp=states['clock'].clock;msg.header.frame_id='world'
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,p)
        msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=map(float,quat)
        require(pub.get_subscription_count()>0 and node.count_publishers(command)==1,'Reference publisher/subscriber mismatch')
        pub.publish(msg);last_q=q.copy();last_h=h;last_progress=progress;sent=True

    def tick(q,stage,h=None,contact=False,free_force=True,search=False,reg=None,sup=None):
        # Observe and check the previous commanded sample before issuing another.
        s=snapshot(contact,free_force)
        if reg is not None:
            fn=float(n@(s['F']-baseline))
            h=reg.update(fn,s['force_stamp'],sim[0]);q=q_at(h)
            stage=('stroke' if reg.phase=='stroke' else ('end_hold' if reg.phase=='end' else ('force_hold' if reg.target>=TARGET_N-1e-9 else 'force_ramp')))
        W,ref,J,Jc,refgap,_=geometry(q)
        # Separate the sphere-center tangential tracking error from deliberate normal deflection.
        c_actual=robot.fk(s['q'])[2]; c_ref=robot.fk(q)[2]
        ce=c_ref-c_actual; e_t=ce-n*(n@ce)
        dF=s['F']-baseline if baseline is not None else np.full(3,np.nan)
        # Supervisor columns describe the currently applied timing state (previous
        # tick); force/error columns describe the newest measurement.
        row=dict(elapsed_sim_s=sim[0]-start,stage=stage,stroke_progress=progress,
                 adaptive_state=sup.state if sup is not None else '',
                 stroke_virtual_time_s=sup.phase_time if sup is not None else float('nan'),
                 stroke_speed_scale=sup.scale if sup is not None else float('nan'),
                 normal_gain_m_per_N_s=reg.gain if reg is not None else float('nan'),
                 raw_relief_active=int(reg.raw_relief) if reg is not None else 0,
                 normal_force_limit_N=PEAK_NORMAL_LIMIT if stroke_enabled and not free_force else NORMAL_FORCE_LIMIT,
                 tangential_error_mm=1000*float(np.linalg.norm(e_t)),
                 center_normal_tracking_error_mm=1000*float(n@ce),
                 tangential_force_N=float(np.linalg.norm(dF-n*(n@dF))),
                 corrected_force_norm_N=float(np.linalg.norm(dF)),
                 tangential_force_limit_N=TANGENTIAL_FORCE_LIMIT if regulation_enabled else SEARCH_TANGENTIAL_LIMIT,
                 reference_gap_mm=1000*refgap,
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
                        f'surface_{k}_m':p0[i],f'projected_surface_{k}_m':p0[i]-e_t[i],f'normal_{k}':n[i],f'center_{k}_m':c_actual[i],f'center_ref_{k}_m':c_ref[i],f'baseline_{k}_N':baseline[i] if baseline is not None else float('nan'),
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
        if sup is not None:
            # This row is feedback relative to the LAST published surface progress.
            # Only after validating it advance the virtual clock and candidate.
            candidate = sup.update(row['delta_normal_N'],reg.filtered,row['lateral_mm'],
                                   row['tangential_force_N'],s['force_stamp'],sim[0])
            if sup.stop_reason:
                reg.stop_reason = sup.stop_reason
                return s,False
            set_progress(candidate)
            q=q_at(h)
            _,ref,_,_,_,_=geometry(q)
            _,_,_,_,g,lateral=geometry(s['q'])
            require(g>=-MAX_MEASURED_INWARD and lateral<=LATERAL_LIMIT,
                    f'Proposed contact geometry guard: gap={1000*g:.3f} mm, lateral={1000*lateral:.3f} mm')
            require(np.linalg.norm(ref-s['p'])*1000<=a.error_guard_mm and np.max(abs(q-s['q']))<=a.joint_guard_rad,
                    'Proposed stroke tracking guard')
            force_guards(s)
        if h is not None:
            # Check every actual interpolated reference; free-space rows keep all collision pairs.
            corridor.check(q,progress,h,contact,2.5e-5)
        publish(q,h)
        # dF and the original force timestamp correspond to the observed sample
        # BEFORE advancing surface progress, not the next desired target.
        if (reg is not None and not free_force and baseline is not None
                and row['delta_normal_N']>=CONTACT_N and s['g']<=CONTACT_NEAR_M):
            publish_contact_visualization(s,dF)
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
        if start_mode=='hover':
            # load() proved this is a stationary screened approach, and the
            # live stationary preflight checked the actual spawn against home.
            print('HOVER START: no home transfer required' if not reverse
                  else 'HOVER RETURN: initial hover reached; no home transfer',flush=True)
            return
        d=data['approach'];stage='return_home' if reverse else 'approach';begin=sim[0];report_next=0.
        duration=float(d['t'][-1])
        print(f'START {stage.upper()} ({duration:.1f} sim s)',flush=True)
        while True:
            next_tick();elapsed=min(duration,sim[0]-begin);u=elapsed/duration
            q,_,_=m06.target(robot,d,(1-u if reverse else u)*d['t'][-1])
            tick(q,stage)
            if elapsed>=report_next:
                print(f'{stage} {elapsed:.1f}/{duration:.1f}s: error={rows[-1]["error_mm"]:.3f} mm',flush=True);report_next+=2.
            if elapsed>=duration:break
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

    def travel(u0,u1,h,duration,stage,free_force=True):
        begin=sim[0]
        while True:
            next_tick();f=min(1.,(sim[0]-begin)/duration)
            set_progress(u0+(u1-u0)*smooth(f))
            tick(q_at(h),stage,h,True,free_force)
            if f>=1.:break
        settled(q_at(h),stage+'_settle',h,True,free_force)

    def collect_bias():
        samples,_=hold(NEAR,BASELINE_S,'baseline_scan')
        unique={item['force_stamp']:item['F'] for item in samples}
        require(len(unique)>=10,'Insufficient distinct force stamps during baseline')
        F0=np.array(list(unique.values()));b=F0.mean(axis=0)
        require(np.max(np.std(F0,axis=0))<=BASELINE_STD_N and np.linalg.norm(b)<=EARLY_FORCE_LIMIT,
                'Unstable or excessive no-contact force baseline')
        return b

    def scan_bias():
        nonlocal baseline,bias_us,bias_values
        knots=np.linspace(0,1,BASELINE_KNOTS);values=[]
        print('START NO-CONTACT BIAS SCAN (3 mm offset)',flush=True)
        for i,u in enumerate(knots):
            if i:travel(knots[i-1],u,NEAR,BASELINE_TRAVEL_S/(BASELINE_KNOTS-1),'baseline_travel')
            values.append(collect_bias())
            print(f'  baseline u={u:.2f}: {values[-1].tolist()} N',flush=True)
        travel(1.,0.,NEAR,BASELINE_TRAVEL_S,'baseline_return')
        repeat=collect_bias()
        require(np.linalg.norm(repeat-values[0])<=BASELINE_REPEAT_N,'Baseline repeatability failed')
        values[0]=repeat;bias_us=knots;bias_values=np.array(values);set_progress(0.)
        metadata['baseline_map']=dict(progress=knots.tolist(),world_force_N=bias_values.tolist(),
                                      note='Measured at 3 mm precontact offset; interpolation, not full gravity/force calibration.')
        metadata['baseline_force_world_N']=baseline.tolist()

    def force_metrics(samples):
        # Deduplicate force timestamps; retain all distinct measurements.
        window={r['force_sample_stamp_s']:r for r in samples}
        v=np.array([r['delta_normal_N'] for r in window.values()])
        e=TARGET_N-v
        return dict(samples=len(v),mean_N=float(v.mean()),std_N=float(v.std()),min_N=float(v.min()),
                    max_N=float(v.max()),rmse_N=float(np.sqrt(np.mean(e**2))),
                    max_abs_error_N=float(np.max(abs(e))),fraction_within_0p5N=float(np.mean(abs(e)<=STROKE_FORCE_TOL_N)),
                    tangential_error_rmse_mm=float(np.sqrt(np.mean([r['tangential_error_mm']**2 for r in samples]))),
                    max_tangential_error_mm=float(max(r['tangential_error_mm'] for r in samples)),
                    peak_tangential_force_N=float(max(r['tangential_force_N'] for r in samples)),
                    mean_tangential_force_N=float(np.mean([r['tangential_force_N'] for r in window.values()])))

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
            v=np.asarray(p[key],float);require(v.shape==(3,) and np.allclose(v,val,atol=1e-9,rtol=0),f'Unexpected RIC {key}: {v}')
        xml=params('/robot_state_publisher',['robot_description'])['robot_description']
        m06.check_live_model(a.urdf,xml,names,home);(a.out/'live_robot.urdf').write_text(xml)
        metadata['live_urdf_sha256']=m06.digest(a.out/'live_robot.urdf')
        s=wait_stationary_home(0)
        metadata['home_check']=dict(q_rad=s['q'].tolist(),tcp_m=s['p'].tolist(),force_N=s['F'].tolist())
        print('M09 LIVE PREFLIGHT PASS: RIC, stable initial configuration, full stroke corridor screened',flush=True)
        if not a.execute:
            result='PREFLIGHT_PASS';reason='No commands published'
        else:
            pub=node.create_publisher(PoseStamped,command,10)
            deadline=time.monotonic()+30
            while pub.get_subscription_count()==0:
                require(time.monotonic()<deadline,'No controller reference subscriber');spin()
            s=wait_stationary_home(1)
            logfile=csvpath.open('w',newline='');start=sim[0];last_tick=None
            approach();hover=info['hover_gap_m']
            print('START DESCENT to 3 mm precontact offset',flush=True)
            normal_move(hover,NEAR,DESCENT_S,'descent');settled(q_at(NEAR),'precontact_settle',NEAR,True)
            scan_bias()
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
                print(f'START STATIONARY FORCE REGULATION: ramp to {TARGET_N:g} N; hold 5 s within +/-0.25 N',flush=True)
                next_report=sim[0]
                while not reg.done and reg.stop_reason is None:
                    next_tick()
                    s,_=tick(q_at(reg.h),'force_ramp',reg.h,True,False,reg=reg)
                    if sim[0]>=next_report:
                        print(f'Fn={rows[-1]["delta_normal_N"]:.3f} N; target={reg.target:.3f} N; '
                              f'filtered={reg.filtered:.3f} N; h_ref={1000*last_h:.3f} mm',flush=True)
                        next_report=sim[0]+1.
                regulation_pass=reg.done and reg.stop_reason is None
                regulation_reason=f'{TARGET_N:g} N hold completed' if regulation_pass else reg.stop_reason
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
                if regulation_pass:
                    reg.begin_phase('stroke',sim[0]);begin=sim[0];stroke_rows_begin=len(rows);next_report=sim[0]
                    supervisor=StrokeSupervisor(a.stroke_duration,a.recovery_timeout,sim[0],s['force_stamp'])
                    stroke_enabled=True
                    previous_state=supervisor.state
                    print(f'START CONTACT STROKE ({a.stroke_duration:g} sim s, {TARGET_N:g} N)',flush=True)
                    while True:
                        next_tick()
                        s,_=tick(q_at(reg.h),'stroke',reg.h,True,False,reg=reg,sup=supervisor)
                        if supervisor.state != previous_state:
                            if supervisor.state=='RECOVER' or previous_state=='RECOVER':
                                print(f'ADAPTIVE {supervisor.state}: u={last_progress:.4f}, Fn={rows[-1]["delta_normal_N"]:.3f} N',flush=True)
                            previous_state=supervisor.state
                        if sim[0]>=next_report:
                            print(f'stroke {100*progress:.1f}%: Fn={rows[-1]["delta_normal_N"]:.3f} N, '
                                  f'Ft={rows[-1]["tangential_force_N"]:.3f} N, '
                                  f'et={rows[-1]["tangential_error_mm"]:.3f} mm, h={1000*last_h:.3f} mm, '
                                  f'scale={supervisor.scale:.2f}, {supervisor.state}',flush=True)
                            next_report=sim[0]+1.
                        if reg.stop_reason or supervisor.phase_time>=supervisor.duration:break
                    stroke_enabled=False  # Restore stationary guard at end hold / release.
                    sr=rows[stroke_rows_begin:]
                    metrics=force_metrics(sr);metrics['completed_fraction']=last_progress
                    metadata['stroke_metrics']=metrics
                    metadata['stroke_supervisor']=supervisor.summary()
                    completed=reg.stop_reason is None and last_progress>=1.-1e-9
                    stroke_pass=bool(completed and metrics['fraction_within_0p5N']>=.95
                                     and metrics['rmse_N']<=.5 and metrics['max_abs_error_N']<=1.)
                    stroke_reason=reg.stop_reason or ('Stroke force metrics passed' if stroke_pass else 'Stroke force metrics failed')
                    # Confirm stationary force at the end before unloading, only if the
                    # stroke completed with valid force feedback.
                    if completed:
                        reg.begin_phase('end',sim[0])
                        while not reg.done and reg.stop_reason is None:
                            next_tick();s,_=tick(q_at(reg.h),'end_hold',reg.h,True,False,reg=reg)
                        metadata['end_hold_pass']=bool(reg.done and reg.stop_reason is None)
                        if not metadata['end_hold_pass']:
                            stroke_pass=False;stroke_reason=reg.stop_reason or 'End hold failed'
                    metadata['stroke_pass']=stroke_pass;metadata['stroke_reason']=stroke_reason
                    print('STROKE: '+str(stroke_reason),flush=True)
                set_progress(last_progress)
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
            if progress>1e-9:
                travel(progress,0.,hover,HOVER_RETURN_S,'hover_return')
            approach(reverse=True)
            destination='initial hover' if start_mode=='hover' else 'home'
            if stroke_pass:
                result='PASS';reason=f'{TARGET_N:g} N tangential stroke passed, force released, returned to {destination}'
            elif regulation_pass:
                result='STROKE_FAIL';reason=str(stroke_reason)+f'; retracted and returned to {destination}'
            elif confirmed:
                result='REGULATION_FAIL';reason=str(regulation_reason)+f'; retracted and returned to {destination}'
            else:
                result='NO_CONTACT';reason=f'No sustained force signature within bounded search; retracted and returned to {destination}'
    except KeyboardInterrupt:reason='Interrupted by operator'
    except Exception as exc:reason=str(exc)
    finally:
        if logfile:logfile.close()
        if pub is not None:node.destroy_publisher(pub)
        if viz_pub is not None:node.destroy_publisher(viz_pub)
        metadata.update(result=result,reason=reason,commands_sent=sent,samples=len(rows),
                        warning='Sampled simulation test only; force measured through K3D40 pipeline with local bias subtraction, not independently calibrated contact pressure or collision-event measurement. Abort stops publishing, not the effort controller; pause/stop Gazebo. No human-contact use.')
        if supervisor is not None:
            metadata['stroke_supervisor']=supervisor.summary()
            # Preserve partial stroke metrics after a hard abort.
            partial=[r for r in rows if r['stage']=='stroke']
            if partial and 'stroke_metrics' not in metadata:
                metadata['stroke_metrics']=force_metrics(partial)
                metadata['stroke_metrics']['completed_fraction']=last_progress
        if rows:
            finite=[r['delta_normal_N'] for r in rows if np.isfinite(r['delta_normal_N'])]
            tangential=[r['tangential_force_N'] for r in rows if np.isfinite(r['tangential_force_N'])]
            corrected=[r['corrected_force_norm_N'] for r in rows if np.isfinite(r['corrected_force_norm_N'])]
            metadata.update(peak_force_N=max(r['force_norm_N'] for r in rows),
                            peak_tangential_force_N=max(tangential) if tangential else None,
                            peak_corrected_force_N=max(corrected) if corrected else None,
                            peak_delta_normal_N=max(finite) if finite else None,
                            min_center_plane_gap_mm=min(r['center_gap_mm'] for r in rows if r['stage'] in ('descent','precontact_settle','baseline','search','contact_confirm','force_ramp','force_hold','stroke','end_hold','retract_to_baseline')) if any(r['stage']=='descent' for r in rows) else None,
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
    ap.add_argument('--start-mode',choices=['home','hover'],default='home')
    ap.add_argument('--visualize-contact-force',action='store_true',
                    help='Publish verified, corrected contact feedback for RViz only')

    ap.add_argument('--normal-force',type=float,default=5.,help='Desired outward normal force [N], 1.0 to 5.0')
    ap.add_argument('--tangential-force-limit',type=float,default=10.,
                    help='Maximum corrected tangential reaction [N], 1.5 to 10.0; not a force reference')
    ap.add_argument('--stroke-duration',type=float,default=20.,help='Nominal forward stroke duration [sim s], 5..30; recovery can extend it')
    ap.add_argument('--recovery-timeout',type=float,default=5.,help='Per-event soft recovery timeout [sim s], 1..8')
    ap.add_argument('--normal-peak-headroom',type=float,default=3.5,
                    help='SIMULATION ONLY: hard peak allowance above target, 1.5..3.5 N; capped at 7.5 N. Never debounced.')
    ap.add_argument('--runtime-manifest',type=Path,required=True,help='Manifest from massage_compliant_world.py; --sdf remains the screened geometry proxy')
    a=ap.parse_args()
    a.compliant_manifest=verify_manifest(a.runtime_manifest,a.sdf,a.urdf)
    require(np.isfinite(a.stroke_duration) and 5.<=a.stroke_duration<=30.,'--stroke-duration must be within 5..30 sim s')
    require(np.isfinite(a.recovery_timeout) and 1.<=a.recovery_timeout<=8.,'--recovery-timeout must be within 1..8 sim s')
    configure_force_limits(a.normal_force, a.tangential_force_limit,a.normal_peak_headroom)
    print(f'M09 v4 compliant simulation: Fn target={TARGET_N:g} N, Ft guard={TANGENTIAL_FORCE_LIMIT:g} N, '
          f'normal guard={NORMAL_FORCE_LIMIT:g} N, corrected total guard={CORRECTED_FORCE_LIMIT:.3f} N, '
          f'raw total guard={FORCE_LIMIT:.3f} N, stroke peak guard={PEAK_NORMAL_LIMIT:g} N, '
          f'nominal stroke={a.stroke_duration:g} sim s, recovery timeout={a.recovery_timeout:g} sim s',flush=True)

    # Reuse M06 bounds unchanged; only the intended pair receives a contact exemption.
    a.world_guard_m=.003;a.self_guard_m=.001;a.error_guard_mm=5.;a.joint_guard_rad=.03
    a.condition_limit=100.;a.feedback_timeout_s=.5;a.wall_stall_s=30.;a.wall_startup_s=90.
    plan=load(a)
    if a.offline_only:
        a.out.mkdir(parents=True,exist_ok=True);p=a.out/'m09_offline.json'
        require(not p.exists(),'Choose a fresh --out directory');p.write_text(json.dumps(dict(result='OFFLINE_PASS',compliant_environment=a.compliant_manifest,requested_normal_force_N=TARGET_N,
            tangential_force_limit_N=TANGENTIAL_FORCE_LIMIT,normal_force_limit_N=NORMAL_FORCE_LIMIT,
            corrected_force_limit_N=CORRECTED_FORCE_LIMIT,raw_force_limit_N=FORCE_LIMIT,
            contact_threshold_N=CONTACT_N,stroke_peak_normal_N=PEAK_NORMAL_LIMIT,
            recovery_timeout_s=a.recovery_timeout,**plan[1][-1]),indent=2)+'\n');return 0
    live_check(a.compliant_manifest)
    return run(a,plan)

if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:sys.exit(130)
    except Exception as exc:print(f'ERROR: {exc}',file=sys.stderr);sys.exit(1)
