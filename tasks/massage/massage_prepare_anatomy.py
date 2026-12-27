#!/usr/bin/env python3
"""M11: prepare a current synthesized 3-DOF anatomy for the existing M10 demo.

No robot reference publishers, no Gazebo, no motion. The existing headless
synthesis launch and controller generator are the sole writers in smm_data.
All plans, the expanded Gazebo URDF, and receipt are per-preparation artifacts.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def synth_hashes(data):
    # Exclude only the runtime controller YAML which the existing Gazebo
    # generator intentionally rewrites. Include the dynamic synthesis YAMLs.
    return {p.name: sha(p) for p in sorted(Path(data).glob('*.yaml'))
            if p.name != 'generated_smm_controllers.yaml'}


def check_synthesis(data, expected):
    require(synth_hashes(data) == expected,
            'Synthesis YAML changed during preparation or since reuse. Regenerate plan.')


def read_json(p):
    return json.loads(Path(p).read_text())


def run(cmd, task, label, stdout=None):
    print(f'\n=== M11 {label} ===', flush=True)
    subprocess.run([str(x) for x in cmd], cwd=task, check=True, stdout=stdout)


def verify_pass(p, status='PASS'):
    report = read_json(p)
    require(report.get('result') == status, f'{p} not {status}')
    return report


def validate_home_urdf(urdf, names, home):
    root = ET.parse(urdf).getroot()
    require(root.tag == 'robot', 'Expected expanded URDF')
    control = root.find("./ros2_control[@name='SMMGazeboSystem']")
    require(control is not None, 'Expanded URDF lacks SMMGazeboSystem; check Gazebo Xacro arguments')
    for name, pos in zip(names, home):
        joint = next((j for j in control.findall('joint') if j.get('name') == name), None)
        require(joint is not None, f'Missing ros2_control joint: {name}')
        ini = joint.find("./state_interface[@name='position']/param[@name='initial_value']")
        require(ini is not None and abs(float(ini.text)-pos) < 1e-10,
                f'Wrong generated initial_value for {name}')


def validate_receipt(receipt):
    """Called again by the launcher before a prepared plan may be reused."""
    require(receipt.get('result') == 'PREPARE_PASS', 'Preparation receipt is not PASS')
    check_synthesis(receipt['data_dir'], receipt['synthesis_sha256'])
    for name, digest in receipt['input_sha256'].items():
        p = Path(name)
        require(p.is_file() and sha(p) == digest, f'Changed/missing input: {p}')
    # The existing M10 also revalidates the approach plan, contact plan,
    # runtime manifest, current synthesis and the live expanded URDF.
    require(verify_pass(Path(receipt['plan_dir'])/'approach_plan.json')['home_q_rad'] == receipt['home_q_rad'],
            'Screened home changed')
    return receipt


def prepare(a):
    task, data, root, sdf, world, generator, defaults, plugin = [
        p.expanduser().resolve() for p in (a.task_dir, a.data_dir, a.prepare_dir,
            a.planning_sdf, a.runtime_sdf, a.generator, a.controller_defaults, a.plugin)]
    xacro=a.xacro_path.expanduser().absolute()  # preserve installed Xacro path as spawn does
    require(task.is_dir() and data.is_dir(), 'Task or synthesis directory missing')
    require(root.parent.is_dir(), 'Preparation parent missing')
    require(not root.exists(), f'Choose a new preparation directory: {root}')
    require(world.parent == sdf.parent and not world.exists() and not world.with_suffix('.manifest.json').exists(),
            'Choose a new runtime SDF beside the planning SDF')
    for f in (sdf, xacro, generator, defaults, plugin):
        require(f.is_file(), f'Missing required input: {f}')
    home = [float(v) for v in a.home_q]
    seed = [float(v) for v in a.ik_seed]
    requested_home = home.copy()
    require(np.isfinite([*home,*seed,a.x0,a.y0,a.y_end,a.stroke,a.stroke_scale,a.grid_mm,a.search_radius_mm,
                         a.normal_force,a.stiffness,a.damping,a.friction]).all(), 'Nonfinite preparation argument')
    require(a.stroke>0 and 0<a.stroke_scale<=1 and 1<=a.normal_force<=5, 'Invalid stroke or force')
    require(a.grid_mm>0 and a.search_radius_mm>=0 and 2<=a.seed_count<=29, 'Invalid scan parameters')
    scripts = {name: task/name for name in ('massage_surface_path.py', 'massage_contact_plan.py',
        'massage_approach_plan.py', 'massage_compliant_world.py')}
    if a.path_mode=='adaptive':
        scripts['massage_surface_feasibility_scan.py'] = task/'massage_surface_feasibility_scan.py'
    for name,p in scripts.items():
        require(p.is_file(), f'Missing {name}; install earlier massage task scripts')
    base_inputs = [sdf,xacro,generator,defaults,plugin,*scripts.values()]
    base_hashes = {str(f):sha(f) for f in base_inputs}
    root.mkdir()
    receipt_path=root/'preparation.json'
    receipt_path.write_text(json.dumps({'result':'RUNNING'},indent=2)+'\n')
    try:
        if a.run_synthesis:
            # Same headless synthesis call as the existing Gazebo spawn launch.
            # The freshness check catches a failed extractor leaving stale YAML
            # even if the outer ros2 launch returns zero.
            started=time.time_ns()
            run(['ros2','launch','smm_synthesis','master_synthesis_ndof.launch.py',
                 'headless:=true',f'data_dir:={data}',f'xacro_path:={xacro}'],task,'HEADLESS SYNTHESIS')
            outputs=('assembly.yaml','gsai0.yaml','gsli0.yaml','Mscomi0.yaml','gst0.yaml',
                     'xi_ai_anat.yaml','gspj0.yaml','xi_pj_anat.yaml','q_pj_anat.yaml','active_joint_names.yaml')
            for name in outputs:
                p=data/name
                require(p.is_file() and p.stat().st_mtime_ns >= started,
                        f'Synthesis did not freshly write {name}; check extractor output. No Gazebo started.')
        for name in ('assembly.yaml','gsai0.yaml','gsli0.yaml','Mscomi0.yaml','gst0.yaml','xi_ai_anat.yaml','active_joint_names.yaml'):
            require((data/name).is_file(),f'Missing synthesis file: {data/name}')
        names=yaml.safe_load((data/'active_joint_names.yaml').read_text())['active_joint_names']
        require(isinstance(names,list) and len(names)==3 and len(set(names))==3 and all(isinstance(n,str) and n for n in names),
                'Only the current 3-DOF massage task is supported')
        baseline=synth_hashes(data)
        # The normal generator remains the sole writer of runtime control data.
        # In hover mode an initial URDF is needed for placement/IK, but it is
        # never spawned. Regenerate the FINAL URDF after the first IK pass.
        control_xacro=data/'generated_gz_ros2_control.xacro'
        control_yaml=data/'generated_smm_controllers.yaml'
        model=root/'model'; model.mkdir()
        urdf=model/'robot.urdf'
        planning_urdf=model/'planning_robot.urdf' if a.start_mode=='hover' else urdf

        def generate_model(target, initial):
            run([sys.executable,generator,'--active-joint-names-yaml',data/'active_joint_names.yaml',
                 '--output-control-xacro',control_xacro,'--output-controller-yaml',control_yaml,
                 '--controller-type','cartesian_robust_impedance','--update-rate','1000',
                 '--controller-defaults-yaml',defaults,'--initial-joint-positions',json.dumps(initial)],
                task,'GENERATE GAZEBO CONTROL')
            check_synthesis(data,baseline)
            with target.open('w') as stream:
                run(['xacro',xacro,'use_gz_ros2_control:=true',
                     f'gz_ros2_control_xacro:={control_xacro}'],task,'EXPAND GAZEBO URDF',stdout=stream)
            validate_home_urdf(target,names,initial)
            check_synthesis(data,baseline)

        generate_model(planning_urdf,home)

        reference=root/('reference_geometry' if a.path_mode=='adaptive' else 'geometry')
        scale=1. if a.path_mode=='adaptive' else a.stroke_scale
        run([sys.executable,scripts['massage_surface_path.py'],'--sdf',sdf,'--x0',a.x0,'--y',a.y0,
             '--y-end',a.y0+scale*(a.y_end-a.y0),'--stroke',a.stroke*scale,
             '--duration','10','--hz','100','--clearance','.020','--normal-force',a.normal_force,
             '--out',reference,'--plot'],task,'GENERATE BENCHMARK GEOMETRY')
        if a.path_mode=='adaptive':
            geom=root/'geometry'
            run([sys.executable,scripts['massage_surface_feasibility_scan.py'],'--data-dir',data,
                 '--urdf',planning_urdf,'--path',reference/'surface_path.csv','--seed',*seed,
                 '--grid-mm',a.grid_mm,'--search-radius-mm',a.search_radius_mm,
                 '--stroke-scale',a.stroke_scale,'--seed-count',a.seed_count,'--out',geom],task,'SURFACE FEASIBILITY SEARCH')
            scan=verify_pass(geom/'surface_scan.json','SCAN_PASS')
            seed=scan['seed_q_rad']
        else:
            geom=reference
        cp=root/'contact_plan'; plan=root/'approach_plan'
        def contact_plan(model_path):
            run([sys.executable,scripts['massage_contact_plan.py'],'--data-dir',data,
                 '--urdf',model_path,'--path',geom/'surface_path.csv','--seed',*seed,'--clearance','.020',
                 '--descent-duration','5','--condition-limit','100','--joint-margin-rad','.05',
                 '--out',cp,'--plot'],task,'DENSE CONTACT PLAN')
            result=verify_pass(cp/'contact_plan.json')
            require(result['joint_names']==names,'Contact planner joint order mismatch')
            check_synthesis(data,baseline)
            return result

        first_plan=contact_plan(planning_urdf)
        if a.start_mode=='hover':
            home=[float(x) for x in first_plan['stages']['hover']['first_q_rad']]
            require(len(home)==len(names) and np.isfinite(home).all(),'Invalid hover configuration')
            print(f'M11 AUTO HOVER: initial_joint_positions={json.dumps(home)}',flush=True)
            generate_model(urdf,home)
            # Changing ros2_control initial_value changes the full URDF hash.
            # Replan against the FINAL model, rather than editing provenance hashes.
            # Keep the same seed and deterministic planning inputs.
            final_plan=contact_plan(urdf)
            require(np.allclose(final_plan['stages']['hover']['first_q_rad'],home,atol=1e-8,rtol=0.),
                    'Final URDF contact plan changed the selected hover; no Gazebo started')
        # Snapshot final generated control data, not the preliminary spawn values.
        snapshot=root/'synthesis_snapshot'; snapshot.mkdir()
        for p in sorted(data.glob('*.yaml')):
            shutil.copy2(p,snapshot/p.name)
        shutil.copy2(control_xacro,snapshot/control_xacro.name)
        check_synthesis(data,baseline)
        # Keep a screened positive-duration stationary approach for existing
        # plan loaders. The runtime skips it only in verified hover mode.
        approach_duration='1' if a.start_mode=='hover' else '40'
        run([sys.executable,scripts['massage_approach_plan.py'],'--urdf',urdf,'--sdf',sdf,
             '--geometry',geom/'geometry.json','--contact-plan',cp/'contact_plan.json',
             '--hover',cp/'hover.csv','--descent',cp/'descent.csv','--contact',cp/'contact.csv',
             '--home-q',*home,'--approach-duration',approach_duration,'--return-duration','40','--hz','100',
             '--condition-limit','100','--joint-margin-rad','.05','--out',plan,'--plot'],task,'APPROACH AND COLLISION SCREENING')
        screened=verify_pass(plan/'approach_plan.json')
        require(screened['home_q_rad']==home,'Screened initial joints differ from spawn configuration')
        check_synthesis(data,baseline)
        run([sys.executable,scripts['massage_compliant_world.py'],'--sdf',sdf,'--urdf',urdf,
             '--plugin',plugin,'--out-sdf',world,'--stiffness',a.stiffness,
             '--damping',a.damping,'--friction',a.friction],task,'GENERATE COMPLIANT WORLD')
        manifest=world.with_suffix('.manifest.json')
        require(manifest.is_file(), 'Compliant world manifest missing')
        check_synthesis(data,baseline)
        for name,digest in base_hashes.items():
            require(sha(name)==digest,f'Input changed during preparation: {name}')
        receipt=dict(result='PREPARE_PASS',task_dir=str(task),data_dir=str(data),
                     xacro_path=str(xacro),controller_defaults_yaml=str(defaults),
                     plan_dir=str(plan),urdf=str(urdf),planning_sdf=str(sdf),
                     runtime_manifest=str(manifest),home_q_rad=home,requested_home_q_rad=requested_home,
                     start_mode=a.start_mode,path_mode=a.path_mode,
                     stroke_scale=a.stroke_scale,geometry_dir=str(geom),run_synthesis=a.run_synthesis,
                     synthesis_sha256=baseline,normal_force_geometry_N=a.normal_force,
                     # The subsequent M10/M09 independently check the plans' complete input hashes.
                     input_sha256={**base_hashes,**{str(f):sha(f) for f in
                        (urdf,manifest,world,cp/'contact_plan.json',plan/'approach_plan.json',geom/'geometry.json',geom/'surface_path.csv')}},
                     note='Offline preparation only. M10 re-expands the same Gazebo Xacro configuration; M09 verifies live model and full corridor before motion.')
        if a.start_mode=='hover':
            receipt['input_sha256'][str(planning_urdf)]=sha(planning_urdf)
        receipt_path.write_text(json.dumps(receipt,indent=2,allow_nan=False)+'\n')
        print(f'\nM11 PREPARE_PASS: {root}\nReuse with prepared_dir:={root}',flush=True)
    except BaseException as e:
        receipt_path.write_text(json.dumps({'result':'PREPARE_FAIL','reason':str(e)},indent=2)+'\n')
        raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('task-dir','data-dir','prepare-dir','planning-sdf','runtime-sdf','xacro-path','generator','controller-defaults','plugin'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--run-synthesis',action='store_true')
    p.add_argument('--start-mode',choices=['home','hover'],default='home')
    p.add_argument('--home-q',nargs=3,type=float,default=[0,0,-.6])
    p.add_argument('--ik-seed',nargs=3,type=float,default=[0,0,-.6])
    p.add_argument('--path-mode',choices=['fixed','adaptive'],default='adaptive')
    p.add_argument('--x0',type=float,default=-.18)
    p.add_argument('--y0',type=float,default=.055)
    p.add_argument('--y-end',type=float,default=.09)
    p.add_argument('--stroke',type=float,default=.09)
    p.add_argument('--stroke-scale',type=float,default=1.)
    p.add_argument('--grid-mm',type=float,default=20.)
    p.add_argument('--search-radius-mm',type=float,default=160.)
    p.add_argument('--seed-count',type=int,default=4)
    p.add_argument('--normal-force',type=float,default=2.)
    p.add_argument('--stiffness',type=float,default=5000.)
    p.add_argument('--damping',type=float,default=30.)
    p.add_argument('--friction',type=float,default=.30)
    prepare(p.parse_args())


if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as e:
        print('M11 PREPARE_FAIL:',e,file=sys.stderr,flush=True)
        sys.exit(1)
