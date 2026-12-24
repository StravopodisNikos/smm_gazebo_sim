#!/usr/bin/env python3
"""Fit raw-frame constant offset and world-frame static payload force using unloaded poses."""
import argparse
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from calibration_common import Monitor, summary, rotation, close, Time

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--poses',type=int,default=6); p.add_argument('--seconds',type=float,default=2.)
    p.add_argument('--matrix',nargs=9,type=float,default=[1,0,0,0,0,1,0,-1,0]); p.add_argument('--sign',type=float,default=1.)
    p.add_argument('--output',default='gravity_fit'); a=p.parse_args()
    C=np.asarray(a.matrix).reshape(3,3)
    if a.poses<3 or not np.allclose(C.T@C,np.eye(3),atol=1e-6): p.error('Need >=3 poses and an orthogonal matrix')
    rclpy.init(args=[]); n=Monitor('payload_gravity_calibration',tf=True)
    rows=[]; rhs=[]; rotations=[]; raw=[]
    try:
        for i in range(a.poses):
            input(f'Pose {i+1}/{a.poses}: move in other terminal, clear wrench, avoid contact, settle, Enter: ')
            d=n.capture(a.seconds); f,sd=summary(d['raw'])
            tf=n.tf.lookup_transform('world','force_sensor_meas_frame',Time())
            R=rotation(tf.transform.rotation); A=R@C*a.sign
            # f_raw = b_raw + A^T g_world (A orthogonal for sign +/-1)
            if abs(a.sign)!=1: raise ValueError('sign must be +1 or -1')
            rows.append(np.hstack((np.eye(3),A.T))); rhs.extend(f); rotations.append(A); raw.append(f)
            print('Raw mean [N]',f,'std',sd,'TCP [m]',summary(d['pose'])[0])
            if np.max(np.ptp(d['pose'][:,1:],axis=0))>.0005: print('WARNING: pose changed during capture; repeat if not stationary.')
        H=np.vstack(rows); y=np.asarray(rhs); sol,_,rank,s=np.linalg.lstsq(H,y,rcond=None)
        b,g=sol[:3],sol[3:]; cond=s[0]/s[-1] if s[-1]>0 else np.inf
        residual=np.array([A@(f-b)-g for A,f in zip(rotations,raw)])
        print('Rank:',rank,'/6; condition:',cond,'\nRaw offset [N]:',b,'\nWorld payload force [N]:',g)
        print('Effective mass [kg] (if gravity only):',np.linalg.norm(g)/9.81,'\nRMS residual [N]:',np.sqrt(np.mean(residual**2)))
        if rank<6 or cond>100: print('WARNING: insufficient orientation diversity; do not use fitted parameters. Try distinct rotations about multiple axes.')
        np.savez(a.output+'.npz',raw=raw,transforms=rotations,offset=b,world_payload=g,rank=rank,condition=cond,residual=residual)
        fig,ax=plt.subplots(); ax.plot(residual,marker='o'); ax.legend(['X','Y','Z']); ax.set(xlabel='Pose index',ylabel='Residual [N]',title='Static payload fit residuals (in-sample)'); ax.grid(); fig.savefig(a.output+'.png',dpi=150); plt.show()
    finally: close(n)
if __name__=='__main__': main()
