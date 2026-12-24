#!/usr/bin/env python3
"""Measure raw/output stamp rates and latest TF age at raw arrival; test exact TF availability immediately and after a delay."""
import argparse
from collections import deque
import time
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from calibration_common import Monitor, RAW, stamp, close, TransformException

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--seconds',type=float,default=10.); p.add_argument('--wait',type=float,default=.15); p.add_argument('--output',default='tf_timing'); a=p.parse_args()
    rclpy.init(args=[]); n=Monitor('force_tf_timing_check',tf=True); rows=[]; pending=deque()
    def exact(t):
        try: return n.tf.can_transform('world','force_sensor_meas_frame',t)
        except TransformException: return False
    def cb(m):
        t=Time.from_msg(m.header.stamp); ts=stamp(m); now=n.get_clock().now().nanoseconds*1e-9
        if ts<=0 or now<=0: return
        try:
            tf=n.tf.lookup_transform('world','force_sensor_meas_frame',Time()); age=ts-stamp(tf)
        except TransformException: age=np.nan
        immediate=exact(t); pending.append((now,ts,age,int(immediate),t))
    sub=n.create_subscription(WrenchStamped,RAW,cb,qos_profile_sensor_data)
    try:
        start=None; deadline=time.monotonic()+max(300.,a.seconds*30)
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.02); now=n.get_clock().now().nanoseconds*1e-9
            if start is None and n.data['world'] and now>0: start=now; pending.clear()
            while pending and now-pending[0][0]>=a.wait:
                _,ts,age,imm,t=pending.popleft(); rows.append((ts,age,imm,int(exact(t))))
            if start is not None and now-start>=a.seconds+a.wait: break
        if start is None or not rows: raise RuntimeError('No timing samples')
        arr=np.array([r for r in rows if start<=r[0]<=start+a.seconds]);
        if not len(arr): raise RuntimeError('No samples in requested interval')
        print('Exact TF available immediately:',arr[:,2].mean(),'after delay:',arr[:,3].mean())
        print('Latest TF age at raw arrival [s], median:',np.nanmedian(arr[:,1]))
        rt=np.asarray([r[0] for r in n.data['raw'] if start<=r[0]<=start+a.seconds]); wt=np.asarray([r[0] for r in n.data['world'] if start<=r[0]<=start+a.seconds])
        if len(rt) and len(wt):
            rt=np.sort(rt); idx=np.searchsorted(rt,wt); nearest=np.minimum(abs(wt-rt[np.clip(idx,0,len(rt)-1)]),abs(wt-rt[np.clip(idx-1,0,len(rt)-1)]))
            print('Nearest raw/output stamp distance [ms], median:',1000*np.median(nearest),'(not a verified sample pairing or end-to-end latency)')
        for k in ('raw','world','pose'):
            t=np.array([r[0] for r in n.data[k] if start<=r[0]<=start+a.seconds]); dt=np.diff(t); dt=dt[dt>0]
            print(k,'samples',len(t),'median stamp rate [Hz]',1/np.median(dt) if len(dt) else 'n/a')
        np.savetxt(a.output+'.csv',arr,delimiter=',',header='raw_stamp_s,latest_tf_age_s,exact_immediate,exact_after_wait',comments='')
        fig,ax=plt.subplots(2,1,sharex=True); t=arr[:,0]-start; ax[0].plot(t,1000*arr[:,1]); ax[0].set_ylabel('Latest TF age [ms]'); ax[1].plot(t,arr[:,2],label='Immediate'); ax[1].plot(t,arr[:,3],label='Delayed',alpha=.6); ax[1].set(xlabel='Simulation time [s]',ylabel='Exact TF available'); ax[1].legend(); fig.tight_layout(); fig.savefig(a.output+'.png',dpi=150); plt.show()
    finally: close(n)
if __name__=='__main__': main()
