#!/usr/bin/env python3
"""Create one independent defaults YAML containing matched RIDOSC and star OFF profiles."""
import argparse, copy, math
from pathlib import Path
import yaml

RID='cartesian_robust_inv_dyn'
RIDOSC_STAR='cartesian_robust_inv_dyn_star'

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    d=yaml.safe_load(a.source.read_text())
    rid=d['controllers'][RID]
    star=d['controllers'][RIDOSC_STAR]
    missing=set(rid)-set(star)
    unexpected={k for k in star if k not in rid and not k.startswith('adaptive_')}
    if missing or unexpected:
        raise ValueError(f'Unexpected profile schema: RIDOSC-only {missing}; star nonadaptive-only {unexpected}')
    if 'adaptive_enabled' not in star:
        raise ValueError('Missing adaptive_enabled')
    for k in ('kp_position','kd_position','lambda_position','k1_position','k2_position',
              'kp_orientation','kd_orientation','lambda_orientation','k1_orientation','k2_orientation'):
        v=star[k]
        if len(v)!=3 or any(not math.isfinite(float(x)) or float(x)<0 for x in v):
            raise ValueError(f'Invalid RIDOSC_STAR gain {k}')
    if star['hold_initial_position'] is not True or star['x_des'] or star['orientation_des'] or star.get('xdot_des'):
        raise ValueError('For this baseline require hold_initial_position=true and empty desired pose/velocity')
    for k in rid:
        if rid[k]!=star[k]:
            print(f'MATCH {k}: {rid[k]} -> {star[k]}')
        rid[k]=copy.deepcopy(star[k])
    star['adaptive_enabled']=False
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with a.out.open('x') as f:
        yaml.safe_dump(d,f,sort_keys=False)
    print('WROTE:',a.out.resolve())
    print('RIDOSC _STAR OFF; RIDOSC common settings matched. Source defaults unchanged.')
    if not any(star['kp_orientation']+star['kd_orientation']+star['k1_orientation']+star['k2_orientation']):
        print('NOTE: All angular feedback gains are zero: translation baseline only; not a 6-DOF pose validation.')
if __name__=='__main__':
    try: main()
    except (OSError,ValueError,KeyError,TypeError,yaml.YAMLError) as e:
        raise SystemExit(f'ERROR: {e}')
