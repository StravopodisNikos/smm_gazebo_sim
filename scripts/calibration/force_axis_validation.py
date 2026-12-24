#!/usr/bin/env python3
"""Measure unloaded/loaded force increments; no wrench or motion commands sent."""
import argparse
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from calibration_common import Monitor, summary, save_csv, close

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--expected', nargs=3, type=float, required=True, metavar=('FX','FY','FZ'))
    p.add_argument('--seconds',type=float,default=2.0)
    p.add_argument('--tolerance',type=float,default=0.25)
    p.add_argument('--output',default='axis_test')
    a=p.parse_args(); rclpy.init(args=[]); n=Monitor('force_axis_validation')
    try:
        input('Clear external force, ensure no contact and settle; press Enter: ')
        b=n.capture(a.seconds)
        input('Apply the requested force in another terminal, wait to settle; press Enter: ')
        l=n.capture(a.seconds)
        base,bs=summary(b['world']); load,ls=summary(l['world'])
        delta=load-base; expected=np.array(a.expected); error=delta-expected
        drift=summary(l['pose'])[0]-summary(b['pose'])[0]
        print('Baseline [N]:',base,'std:',bs,'\nLoaded [N]:',load,'std:',ls)
        print('Measured increment:',delta,'Expected:',expected,'Error:',error)
        print('TCP displacement [mm]:',1000*drift)
        print('Component tolerance:', 'PASS' if np.max(np.abs(error))<=a.tolerance else 'FAIL')
        print('A nonzero pose change can change the uncompensated gravity baseline.')
        for label, dataset in [('baseline',b),('loaded',l)]:
            for k,v in dataset.items(): save_csv(f'{a.output}_{label}_{k}.csv',v)
        fig,ax=plt.subplots(); x=np.arange(3)
        ax.bar(x-.18,expected,.36,label='Applied'); ax.bar(x+.18,delta,.36,label='Measured increment')
        ax.errorbar(x+.18,delta,yerr=np.hypot(bs,ls),fmt='none',capsize=3)
        ax.set(xticks=x,xticklabels=['X','Y','Z'],ylabel='Force [N]',title='Static force-axis validation'); ax.legend(); ax.grid(axis='y',alpha=.3)
        fig.savefig(a.output+'.png',dpi=150); plt.show()
    finally: close(n)
if __name__=='__main__': main()
