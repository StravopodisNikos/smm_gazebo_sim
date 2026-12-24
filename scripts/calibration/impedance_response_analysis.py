#!/usr/bin/env python3
"""Capture a manual step-force experiment and compare displacement with nominal M-D-K step response."""
import argparse
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from calibration_common import Monitor, summary, save_csv, close

def step_response(t,m,d,k,f):
    wn=np.sqrt(k/m); z=d/(2*np.sqrt(m*k)); t=np.maximum(t,0.)
    if z<1-1e-6:
        wd=wn*np.sqrt(1-z*z); y=1-np.exp(-z*wn*t)*(np.cos(wd*t)+z*wn/wd*np.sin(wd*t))
    elif z>1+1e-6:
        r1=-wn*(z-np.sqrt(z*z-1)); r2=-wn*(z+np.sqrt(z*z-1)); y=1+(r2*np.exp(r1*t)-r1*np.exp(r2*t))/(r1-r2)
    else: y=1-(1+wn*t)*np.exp(-wn*t)
    return f/k*y

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--axis',choices=['x','y','z'],default='x'); p.add_argument('--mass',type=float,default=2.5); p.add_argument('--damping',type=float,default=90.); p.add_argument('--stiffness',type=float,default=1200.); p.add_argument('--force',type=float,required=True,help='Expected signed step force in N'); p.add_argument('--seconds',type=float,default=12.); p.add_argument('--baseline-seconds',type=float,default=2.); p.add_argument('--output',default='impedance_test'); a=p.parse_args()
    if min(a.mass,a.stiffness,a.seconds,a.baseline_seconds)<=0 or a.damping<0 or a.force==0:p.error('Invalid model or experiment parameters')
    i='xyz'.index(a.axis); rclpy.init(args=[]); n=Monitor('impedance_response_analysis',debug=True)
    try:
        input('Hold a fixed desired pose; clear all applied forces; settle and press Enter: ')
        b=n.capture(a.baseline_seconds,keys=('world','pose')); f0=summary(b['world'])[0][i]; x0=summary(b['pose'])[0][i]
        print(f'BASELINE COMPLETE. Apply {a.force} N along {a.axis} NOW in another terminal. Keep it applied until capture completes.',flush=True)
        d=n.capture(a.seconds,keys=('world','pose')); print('Capture complete; clear the wrench now.')
        for k,v in d.items(): save_csv(f'{a.output}_{k}.csv',v)
        f=d['world'][:,i+1]-f0; pos=d['pose'][:,i+1]-x0; tf=d['world'][:,0]; tp=d['pose'][:,0]
        hits=np.flatnonzero(f*np.sign(a.force)>=.1*abs(a.force))
        if not len(hits): raise RuntimeError('No detected force onset; retry with a longer capture')
        t0=tf[hits[0]]; end=min(tf[-1],tp[-1]); tail=max(t0,end-1.0); fm=f[(tf>=tail)&(tf<=end)]; xm=pos[(tp>=tail)&(tp<=end)]
        if not len(fm) or not len(xm): raise RuntimeError('No common tail window')
        fs=fm.mean(); xs=xm.mean(); ideal=fs/a.stiffness; t=tp-t0; model=np.where(t>=0,step_response(t,a.mass,a.damping,a.stiffness,fs),0.)
        print('Mean tail force [N]:',fs,'tail force std:',fm.std(),'Mean tail displacement [mm]:',1000*xs,'tail displacement std [mm]:',1000*xm.std()); print('Ideal nominal displacement [mm]:',1000*ideal,'effective stiffness [N/m]:',fs/xs if abs(xs)>1e-8 else 'undefined')
        print('Tail means are not proof of settling; inspect plots. Reference assumes a constant step, no robust terms or saturation.')
        fig,ax=plt.subplots(2,1,sharex=True); ax[0].plot(tf-t0,f,label='Measured controller-input increment'); ax[0].axhline(a.force,ls='--',label='Requested applied force'); ax[0].set_ylabel('Force [N]'); ax[0].legend(); ax[1].plot(t,pos*1000,label='Measured'); ax[1].plot(t,model*1000,'--',label='Ideal nominal step'); ax[1].set(xlabel='Time from force onset [s]',ylabel='Displacement [mm]'); ax[1].legend(); fig.tight_layout(); fig.savefig(a.output+'.png',dpi=150); plt.show()
    finally: close(n)
if __name__=='__main__': main()
