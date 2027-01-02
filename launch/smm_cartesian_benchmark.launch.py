"""One-call RIDOSC* free-space benchmark: existing synthesis/spawn/RViz + gated task.
Default is preflight only. No controller code or gains are changed.
"""
import json
from pathlib import Path
import re
import sys
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    val=lambda k:LaunchConfiguration(k).perform(context)
    def flag(k):
        x=val(k)
        if x not in ('true','false'):raise ValueError(k+' must be true or false')
        return x=='true'
    share=Path(get_package_share_directory('smm_gazebo_sim'))
    task=Path(val('task_dir')).expanduser().resolve()
    script=task/'cartesian_rectangle_benchmark.py'
    if not script.is_file():raise RuntimeError('Missing benchmark script: '+str(script))
    if not re.fullmatch(r'[A-Za-z0-9_-]+',val('anatomy')):raise ValueError('Invalid anatomy label')
    home=json.loads(val('home_q'))
    if len(home)!=3 or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in home):
        raise ValueError('home_q must contain three finite numbers')
    world=Path(val('world')).expanduser()
    if not world.is_absolute():world=share/'worlds'/world
    world=world.resolve()
    if not world.is_file():raise RuntimeError('Missing SDF: '+str(world))
    spawn_args=dict(controller_type='cartesian_robust_inv_dyn_star',
        run_synthesis=val('run_synthesis'),data_dir=val('data_dir'),xacro_path=val('xacro_path'),
        initial_joint_positions=json.dumps(home),world=str(world),activate_controller='true',
        start_k3d40_force_pipeline='false',start_rqt_plot='false',
        start_rviz=val('start_rviz'),start_ellipsoid_viz=val('start_ellipsoid_viz'))
    if val('controller_defaults_yaml'):
        spawn_args['controller_defaults_yaml']=val('controller_defaults_yaml')
    spawn=IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(share/'launch'/'spawn_smm_gazebo_control_with_rviz.launch.py')),
        launch_arguments=spawn_args.items())
    cmd=[
        sys.executable, '-u', str(script),
        '--controller', 'ridosc_star',
        '--world', str(world)
    ]
    for key in ('anatomy','side','side_duration','transit_duration','direction','placement','search_seeds','seed_step','adaptive','startup_timeout'):
        cmd+=['--'+key.replace('_','-'),val(key)]
    if val('side_y'):cmd+=['--side-y',val('side_y')]
    if val('start_xyz'):
        q=json.loads(val('start_xyz'))
        if len(q)!=3 or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in q):
            raise ValueError('start_xyz must be three finite world coordinates')
        cmd+=['--start-xyz',*map(str,q)]
    if flag('execute_task'):cmd.append('--execute')
    if flag('plot'):cmd.append('--plot')
    # The task waits for the active controller, live robot description, sim clock,
    # feedback, stable home and successful screening. No fixed TimerAction delay.
    process=ExecuteProcess(cmd=cmd,cwd=str(task),name='ridosc_star_rectangle_task',output='screen')
    def finished(event,ctx):
        if getattr(ctx,'is_shutdown',False):return []
        if event.returncode!=0:
            return [LogInfo(msg='RIDOSC* benchmark failed; shutting down simulation.'),
                    EmitEvent(event=Shutdown(reason='RIDOSC* benchmark failed'))]
        return [LogInfo(msg='RIDOSC* benchmark completed. Gazebo/RViz remain open; Ctrl-C to stop.')]
    return [RegisterEventHandler(OnProcessExit(target_action=process,on_exit=finished)),spawn,process]


def generate_launch_description():
    root=Path.home()/'ros2_ws/src/smm_class_pkgs'
    args=dict(task_dir=str(root/'smm_control/smm_gazebo_sim/tasks/free_motion'),
              data_dir=str(root/'smm_data/synthesis/yaml'),
              xacro_path='urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro',
              run_synthesis='true',home_q='[0.0,0.0,-0.6]',
              controller_defaults_yaml='',world='smm_empty_world.sdf',
              anatomy='A',side='0.10',side_y='',side_duration='15.0',transit_duration='20.0',
              start_xyz='',placement='auto',direction='auto',search_seeds='28',seed_step='0.3',adaptive='on',
              startup_timeout='240.0',execute_task='false',plot='true',
              start_rviz='true',start_ellipsoid_viz='true')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in args.items()]
                             +[OpaqueFunction(function=setup)])
