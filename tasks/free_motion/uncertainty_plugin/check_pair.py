#!/usr/bin/env python3
"""Rectangle-specific comparison adapter. Use smm_uncertainty.py verify-pair for task-independent checks."""
import argparse,csv,json,math
from pathlib import Path
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('off',type=Path);p.add_argument('on',type=Path)
    a=p.parse_args()
    x,y=[json.loads((d/'rectangle_summary.json').read_text()) for d in (a.off,a.on)]
    for key in ('anatomy','controller','reference_mode','world_sha256','script_sha256'):
        if x.get(key)!=y.get(key):raise SystemExit('MISMATCH: '+key)
    if (a.off/'uncertainty/live_link_inertia.csv').read_bytes()!=(a.on/'uncertainty/live_link_inertia.csv').read_bytes():
        raise SystemExit('MISMATCH: actual Gazebo link inertials')
    for key in ('case_sha256','plant_manifest','profile_sha256','duration_s'):
        if x['uncertainty'][key]!=y['uncertainty'][key]:
            raise SystemExit('MISMATCH: uncertainty '+key)
    for key in set(x['controller_parameters'])|set(y['controller_parameters']):
        if key!='adaptive_enabled' and x['controller_parameters'].get(key)!=y['controller_parameters'].get(key):
            raise SystemExit('MISMATCH: controller parameter '+key)
    if x['controller_parameters']['adaptive_enabled'] is not False or y['controller_parameters']['adaptive_enabled'] is not True:
        raise SystemExit('Expected OFF then ON')
    for key in ('sides_m','side_duration_s','transit_duration_s'):
        if x['offline_plan'][key]!=y['offline_plan'][key]:raise SystemExit('MISMATCH: plan '+key)
    if (a.off/'uncertainty/disturbance_profile.tsv').read_bytes()!=(a.on/'uncertainty/disturbance_profile.tsv').read_bytes():
        raise SystemExit('MISMATCH: actual random profile')
    # Compare planned TCP reference at every task sample, ignoring absolute time
    # and allowing 0.1 mm numerical/settling discrepancy. Do not compare output
    # rows indexed by command arrival (asynchronous).
    def planned(d):
        with (d/'rectangle_plan.csv').open() as stream:
            return [(r['stage'],float(r['time_s']),*[float(r[k]) for k in ('x_m','y_m','z_m')])
                    for r in csv.DictReader(stream)]
    u,v=planned(a.off),planned(a.on)
    if len(u)!=len(v) or any(r[0]!=s[0] or abs(r[1]-s[1])>1e-8 or math.dist(r[2:],s[2:])>1e-4 for r,s in zip(u,v)):
        raise SystemExit('MISMATCH: actual screened task references')
    print('PAIR MATCH: same plant, profile, controller gains and screened task')
    for label,m in [('OFF',x),('ON',y)]:
        print(label,m['result'],m.get('reason'),m.get('stroke_metrics',{}))
    if x['result']!='PASS' or y['result']!='PASS':
        print('At least one failed. Report completion/abort; do not compare full-stroke work for unequal durations.')
if __name__=='__main__':main()
