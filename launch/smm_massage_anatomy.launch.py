"""M11: one-call synthesis, preparation and M10 Gazebo/RViz massage (3 DOF).

Only start the existing M10 launch after the preparation child exits PASS.
A prepared directory can be reused for a different desired force/duration.
Default is live preflight, not trajectory execution.
"""
from datetime import datetime, timezone
import importlib.util
import json
from pathlib import Path
import re
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def setup(context):
    def val(k):
        return LaunchConfiguration(k).perform(context)

    def flag(k):
        s=val(k).lower()
        require(s in ('true','false'),f'{k}: expected true/false')
        return s=='true'

    task=Path(val('task_dir')).expanduser().resolve()
    require(task.is_dir(),f'Missing task directory: {task}')
    def path(v):
        p=Path(v).expanduser()
        return (p if p.is_absolute() else task/p).resolve()

    package=Path(get_package_share_directory('smm_gazebo_sim'))
    m10=package/'launch/smm_massage_task_demo.launch.py'
    helper=task/'massage_prepare_anatomy.py'
    require(m10.is_file() and helper.is_file(),'Install M10 and M11 files first')
    spec=importlib.util.spec_from_file_location('m11_prepare',helper)
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    force,duration=float(val('normal_force')),float(val('stroke_duration'))
    require(1<=force<=5 and 5<=duration<=30,'M09 allows 1..5 N and 5..30 s')
    execute,prepare_only=flag('execute_task'),flag('prepare_only')
    require(not(prepare_only and execute),'prepare_only and execute_task cannot both be true')
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    data=path(val('data_dir'))
    label=val('anatomy')
    require(re.fullmatch(r'[A-Za-z0-9_-]+',label) is not None,'Invalid anatomy label')
    base=task/'results'/f'anatomy_{label}'
    prepared=val('prepared_dir')
    requested_mode=val('start_mode')
    require(requested_mode in ('auto','home','hover'),'start_mode must be auto, home or hover')
    require(val('visualization_point') in ('contact_point','tcp'), 'visualization_point must be contact_point or tcp')
    for key in ('visualize_tcp_path','visualize_contact_force'):
        flag(key)
    prep=path(prepared) if prepared else base/f'prepared_{stamp}'
    receipt_path=prep/'preparation.json'

    def start_m10():
        r=mod.validate_receipt(mod.read_json(receipt_path))
        # New receipts fix the mode. Legacy receipts have no mode: retain
        # home by default, but accept an explicit hover request if the already
        # screened spawn equals the first planned hover (e.g. manual E setup).
        mode=r.get('start_mode')
        if mode is None:
            mode='hover' if requested_mode=='hover' else 'home'
            if mode=='hover':
                report=mod.verify_pass(Path(r['plan_dir'])/'approach_plan.json')
                paths=[Path(p) for p in report['input_sha256'] if Path(p).name=='contact_plan.json']
                require(len(paths)==1,'Missing contact plan provenance')
                cp=mod.verify_pass(Path(r['task_dir'])/paths[0])
                first=cp['stages']['hover']['first_q_rad']
                require(len(first)==len(r['home_q_rad'])==3 and
                        all(abs(x-y)<=1e-8 for x,y in zip(first,r['home_q_rad'])),
                        'Legacy preparation did not start at hover; generate a new hover preparation')
        require(mode in ('home','hover'),'Invalid prepared start mode')
        require(requested_mode in ('auto',mode),'Requested start_mode differs from preparation; generate a new preparation')
        if prepare_only:
            return [LogInfo(msg=f'M11 PREPARE_PASS: {prep}; no Gazebo started')]
        # Runtime-specific logs never overwrite earlier experiments. Reuse does
        # not regenerate synthesis or plans, and the original M10 preflight remains.
        suffix='execute' if execute else 'preflight'
        out=prep/f'{suffix}_{force:g}N_{duration:g}s_{stamp}'
        args={k:r[k] for k in ('task_dir','data_dir','xacro_path','controller_defaults_yaml',
                               'plan_dir','urdf','planning_sdf','runtime_manifest')}
        args.update(out=str(out),normal_force=val('normal_force'),stroke_duration=val('stroke_duration'),
                    execute_task=val('execute_task'),start_mode=mode)
        for k in ('metrics_rate','kinematic_display_scale','dynamic_display_scale',
                  'mass_matrix_representation','body_frame_selection','startup_timeout','rviz_config',
                  'visualize_tcp_path','visualize_contact_force','force_arrow_scale','force_arrow_spacing','visualization_point'):
            args[k]=val(k)
        include=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(m10)),launch_arguments=args.items())
        return [LogInfo(msg=f'M11 preparation verified: {prep}; starting existing M10'),
                GroupAction(actions=[include],scoped=True)]

    if prepared:
        # This is explicit reuse of a saved preparation; never rerun synthesis.
        # File fingerprints and live checks prevent silently using stale data.
        return start_m10()

    base.mkdir(parents=True,exist_ok=True)
    sdf=path(val('planning_sdf'))
    # The existing compliant generator requires the output beside its source SDF.
    runtime_sdf=sdf.parent/f'smm_interaction_massage_compliant_auto_{label}_{stamp}.sdf'
    xacro=Path(val('xacro_path')).expanduser()
    # Match spawn's package-relative Xacro resolution exactly.
    if not xacro.is_absolute():
        xacro=Path(get_package_share_directory('smm_synthesis'))/xacro
    # Do NOT resolve symlinks before calling xacro: the spawn launch uses the
    # installed package path, and relative includes can depend on that path.
    xacro=xacro.absolute()
    generator=Path(get_package_prefix('smm_gazebo_sim'))/'lib/smm_gazebo_sim/generate_smm_gazebo_control_files.py'
    defaults=(path(val('controller_defaults_yaml')) if val('controller_defaults_yaml') else
              Path(get_package_share_directory('smm_controllers'))/'config/controller_defaults.yaml')

    def triple(k):
        q=json.loads(val(k))
        require(isinstance(q,list) and len(q)==3,f'{k} must be a JSON list of 3 values')
        return [str(float(x)) for x in q]

    cmd=[sys.executable,'-u',str(helper),'--task-dir',str(task),'--data-dir',str(data),
         '--prepare-dir',str(prep),'--planning-sdf',str(sdf),'--runtime-sdf',str(runtime_sdf),
         '--xacro-path',str(xacro),'--generator',str(generator),'--controller-defaults',str(defaults),
         '--plugin',str(path(val('plugin'))),'--home-q',*triple('home_q'),'--ik-seed',*triple('ik_seed'),
         '--start-mode','hover' if requested_mode=='auto' else requested_mode]
    for key in ('path_mode','x0','y0','y_end','stroke','stroke_scale','grid_mm',
                'search_radius_mm','seed_count','normal_force','stiffness','damping','friction'):
        cmd+=['--'+key.replace('_','-'),val(key)]
    if flag('run_synthesis'):
        cmd.append('--run-synthesis')
    process=ExecuteProcess(cmd=cmd,cwd=str(task),name='m11_prepare_anatomy',output='screen')

    def finished(event,ctx):
        if getattr(ctx,'is_shutdown',False):
            return []
        if event.returncode!=0:
            return [LogInfo(msg=f'M11 preparation failed ({event.returncode}); no Gazebo task started.'),
                    EmitEvent(event=Shutdown(reason='Offline preparation failed'))]
        try:
            return start_m10()
        except Exception as e:
            return [LogInfo(msg=f'M11 preparation verification failed: {e}'),
                    EmitEvent(event=Shutdown(reason='Preparation verification failed'))]

    return [RegisterEventHandler(OnProcessExit(target_action=process,on_exit=finished)),process]


def generate_launch_description():
    root=Path.home()/'ros2_ws/src/smm_class_pkgs'
    args={
        'task_dir':str(root/'smm_control/smm_gazebo_sim/tasks/massage'),
        'data_dir':str(root/'smm_data/synthesis/yaml'),
        'xacro_path':'urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro',
        'anatomy':'B','run_synthesis':'true','prepared_dir':'','prepare_only':'false',
        'planning_sdf':'../../worlds/smm_interaction_massage_mesh.sdf',
        'plugin':'compliant_contact/build/libsmm_compliant_contact.so','controller_defaults_yaml':'',
        'start_mode':'auto',
        'visualize_tcp_path':'true','visualize_contact_force':'true',
        'visualization_point':'contact_point',
        'force_arrow_scale':'0.015','force_arrow_spacing':'0.005',
        'home_q':'[0.0,0.0,-0.6]','ik_seed':'[0.0,0.0,-0.6]',
        'path_mode':'adaptive','x0':'-0.18','y0':'0.055','y_end':'0.09','stroke':'0.09',
        'stroke_scale':'1.0','grid_mm':'20','search_radius_mm':'160','seed_count':'4',
        'stiffness':'5000','damping':'30','friction':'0.30',
        'normal_force':'2.0','stroke_duration':'20.0','execute_task':'false',
        'metrics_rate':'20.0','kinematic_display_scale':'1.0','dynamic_display_scale':'0.1',
        'mass_matrix_representation':'body','body_frame_selection':'com','startup_timeout':'120.0','rviz_config':'',
    }
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in args.items()],OpaqueFunction(function=setup)])
