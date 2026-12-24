#!/usr/bin/env python3
"""Live read-only RIC diagnostics. Headerless condition numbers use receipt simulation time."""
import argparse
import time
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from calibration_common import Monitor, close

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--window',type=float,default=20.); p.add_argument('--limits',nargs='+',type=float,default=[80.,55.,55.]); p.add_argument('--output',default='conditioning'); a=p.parse_args()
    rclpy.init(args=[]); n=Monitor('cartesian_conditioning_plot',debug=True)
    fig,ax=plt.subplots(6,1,sharex=True,figsize=(11,13)); plt.show(block=False)
    titles=['Desired (dashed) and actual TCP [m]','Position error [mm]','Jacobian condition (log scale)','Singular values (log scale)','Commanded joint effort [Nm]','World force [N]']
    origin=None
    def draw(k,axis,now,style='-',scale=1.,names=None,positive=False):
        rows=[r for r in n.data[k] if now-a.window<=r[0]<=now]
        if not rows:return
        d=np.asarray(rows); vals=d[:,1:]*scale
        if positive: vals=np.where((vals>0)&np.isfinite(vals),vals,np.nan)
        for i in range(vals.shape[1]):
            name=names[i] if names and i<len(names) else str(i+1)
            axis.plot(d[:,0]-origin,vals[:,i],style,label=f'{k} {name}',color=f'C{i%10}')
    try:
        last=0.
        while rclpy.ok() and plt.fignum_exists(fig.number):
            rclpy.spin_once(n,timeout_sec=.02)
            if time.monotonic()-last<.25: plt.pause(.001); continue
            last=time.monotonic(); now=n.get_clock().now().nanoseconds*1e-9
            if now<=0: plt.pause(.01); continue
            if origin is None: origin=now
            for i,axis in enumerate(ax): axis.clear(); axis.set_title(titles[i],loc='left',fontsize=10); axis.grid(alpha=.25)
            draw('pose',ax[0],now,names=['X','Y','Z']); draw('desired',ax[0],now,'--',names=['X','Y','Z']); draw('error',ax[1],now,scale=1000.,names=['X','Y','Z']); draw('condition',ax[2],now,positive=True); ax[2].set_yscale('log'); ax[2].axhline(500,ls=':',label='historical soft limit'); ax[2].axhline(2000,ls='--',label='historical hard limit'); draw('sigma',ax[3],now,positive=True); ax[3].set_yscale('log'); draw('torque',ax[4],now,names=n.names.get('torque')); 
            for i,l in enumerate(a.limits):
                ax[4].axhline(l,color=f'C{i%10}',ls=':',alpha=.5); ax[4].axhline(-l,color=f'C{i%10}',ls=':',alpha=.5)
            draw('world',ax[5],now,names=['X','Y','Z'])
            for axis in ax:
                h,l=axis.get_legend_handles_labels()
                if h: axis.legend(loc='upper right',fontsize=7,ncol=3)
            ax[-1].set(xlabel='Simulation time relative to plot start [s]',xlim=(max(0,now-origin-a.window),max(a.window,now-origin)))
            fig.tight_layout(); fig.canvas.draw_idle(); plt.pause(.01)
    except KeyboardInterrupt: pass
    finally:
        for k in ('pose','desired','error','condition','sigma','torque','world'):
            if n.data[k]:
                d=np.asarray(n.data[k]); np.savetxt(f'{a.output}_{k}.csv',d,delimiter=',',header='time_s,'+','.join(f'value_{i+1}' for i in range(d.shape[1]-1)),comments='')
        close(n); plt.close(fig)
if __name__=='__main__': main()
