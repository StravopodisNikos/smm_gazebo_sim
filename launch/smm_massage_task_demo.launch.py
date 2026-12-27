"""M10: launch the validated compliant massage task with live TCP ellipsoids.

Source workspace task files remain the single source of truth. No synthesis
is performed here: regenerate the screened plan and manifest after reconfiguration.
"""
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KIN = '/smm/kinematic_manipulability_ellipsoid_trans_ndof'
DYN = '/smm/dynamic_manipulability_ellipsoid_trans_ndof'
JOINTS = '/massage/metrics/joint_states'
TCP_PATH = '/smm_viz/executed_tcp_path'
FORCE_PATH = '/smm_viz/massage_contact_force'
CONTACT_WRENCH = '/massage/visualization/contact_wrench'
CONTACT_POSE = '/massage/contact_point_pose'
TCP_POSE = '/smm_cartesian_controller/current_cartesian_state'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def make_rviz(source, target, show_tcp=True, show_force=True, visualization_point='tcp'):
    """Preserve existing robot/TF/controller displays; add both ellipsoid pairs."""
    doc = yaml.safe_load(source.read_text())
    manager = doc['Visualization Manager']
    manager.setdefault('Global Options', {})['Fixed Frame'] = 'world'
    displays = manager.setdefault('Displays', [])
    for kind in ('kinematic', 'dynamic'):
        for axes in (False, True):
            topic = '/smm_viz/massage_' + kind + ('_axes' if axes else '_ellipsoid')
            name = 'Massage ' + kind.capitalize() + (' principal axes' if axes else ' ellipsoid')
            displays[:] = [d for d in displays if d.get('Name') != name]
            displays.append({
                'Class': 'rviz_default_plugins/' + ('MarkerArray' if axes else 'Marker'),
                'Name': name, 'Enabled': True, 'Value': True,
                'Topic': {'Value': topic, 'Depth': 5, 'History Policy': 'Keep Last',
                          'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile'},
                'Namespaces': {},
            })
    # Deduplicate the existing generic TCP path display by topic, not name.
    # The source RViz file may already contain the user's manually added trace.
    def topic_of(display):
        topic = display.get('Topic','')
        return topic.get('Value','') if isinstance(topic,dict) else topic

    def configure_marker_array(name, topic, enabled):
        displays[:] = [d for d in displays if topic_of(d)!=topic and d.get('Name')!=name]
        displays.append({
            'Class':'rviz_default_plugins/MarkerArray', 'Name':name,
            'Enabled':enabled, 'Value':enabled, 'Namespaces':{},
            'Topic':{'Value':topic,'Depth':5,'History Policy':'Keep Last',
                     'Reliability Policy':'Reliable','Durability Policy':'Volatile'}
        })

    configure_marker_array('Executed contact-point path' if visualization_point=='contact_point'
                           else 'Executed TCP path', TCP_PATH, show_tcp)
    configure_marker_array('Applied contact force (N)', FORCE_PATH, show_force)
    target.write_text(yaml.safe_dump(doc, sort_keys=False))


def setup(context):
    def val(k):
        return LaunchConfiguration(k).perform(context)

    def truth(k):
        s = val(k).lower()
        require(s in ('true', 'false'), f'{k} must be true or false')
        return s == 'true'

    task = Path(val('task_dir')).expanduser().resolve()
    data = Path(val('data_dir')).expanduser().resolve()

    def path(k):
        p = Path(val(k)).expanduser()
        return (p if p.is_absolute() else task / p).resolve()

    plan, urdf, sdf, manifest, out = map(path, ('plan_dir', 'urdf', 'planning_sdf',
                                               'runtime_manifest', 'out'))
    force, duration, rate = map(lambda k: float(val(k)), ('normal_force', 'stroke_duration', 'metrics_rate'))
    scales = [float(val(k)) for k in ('kinematic_display_scale', 'dynamic_display_scale')]
    timeout = float(val('startup_timeout'))
    mode=val('start_mode')
    require(mode in ('home','hover'),'Invalid start_mode')
    show_tcp=truth('visualize_tcp_path'); show_force=truth('visualize_contact_force')
    visualization_point=val('visualization_point')
    require(visualization_point in ('contact_point','tcp'),'visualization_point must be contact_point or tcp')
    use_contact=visualization_point=='contact_point'
    pose_topic=CONTACT_POSE if use_contact else TCP_POSE
    arrow_scale=float(val('force_arrow_scale')); arrow_spacing=float(val('force_arrow_spacing'))
    require(math.isfinite(arrow_scale) and 0<arrow_scale<=.1 and
            math.isfinite(arrow_spacing) and 0<=arrow_spacing<=.1,'Invalid force visualization scale/spacing')
    require(1 <= force <= 5 and 5 <= duration <= 30, 'M09 bounds: 1..5 N, 5..30 s')
    require(1 <= rate <= 100 and all(math.isfinite(s) and 0 < s <= 10 for s in scales),
            'Invalid metrics rate or display scales')
    require(math.isfinite(timeout) and timeout > 0, 'Invalid startup timeout')
    require(val('mass_matrix_representation') in ('body', 'spatial'), 'Expected body or spatial')
    require(val('body_frame_selection') in ('com', 'joint'), 'Expected com or joint')
    require(not out.exists(), f'Choose a new output directory: {out}')

    # Verify the exact same manifest that M09 will check again.
    spec = importlib.util.spec_from_file_location('m10_compliant_world', task / 'massage_compliant_world.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    m = module.verify_manifest(manifest, sdf, urdf)
    report = json.loads((plan / 'approach_plan.json').read_text())
    require(report['result'] == 'PASS', 'Approach plan is not PASS')
    hashes = report['input_sha256']
    for name, digest in hashes.items():
        p = Path(name)
        if not p.is_absolute():
            p = task / p
        require(p.is_file() and sha(p) == digest, f'Missing/changed screened input: {p}')
    require(sha(sdf) in hashes.values() and sha(urdf) in hashes.values(), 'Plan SDF/URDF mismatch')
    cp_paths = [Path(p) for p in hashes if Path(p).name == 'contact_plan.json']
    require(len(cp_paths) == 1, 'Expected one contact plan')
    cp_path=(task / cp_paths[0]).resolve()
    cp = json.loads(cp_path.read_text())
    for name, digest in cp['input_sha256'].items():
        if Path(name).suffix in ('.yaml', '.yml'):
            p = data / Path(name).name
            require(p.is_file() and sha(p) == digest, f'Selected synthesis data differs from screened data: {p}')
    helper = task / 'massage_demo_runtime.py'
    executor = task / 'massage_trajectory_force_regulator_v4.py'
    require(helper.is_file() and executor.is_file(), 'Missing M10 helper or M09 executor')
    spec = importlib.util.spec_from_file_location('m10_runtime', helper)
    runtime = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runtime)
    names = runtime.active_names(data)
    require(names == report['joint_names'], 'Active joint order differs from screened order')
    home = report['home_q_rad']
    require(len(home) == 3 and all(math.isfinite(x) for x in home), 'Invalid screened home')
    if mode=='hover':
        first=cp['stages']['hover']['first_q_rad']
        require(len(first)==3 and all(abs(x-y)<=1e-8 for x,y in zip(home,first)),
                'Hover mode requires an initial configuration equal to the first planned hover point')
    base = Path(get_package_share_directory('smm_gazebo_sim'))
    cfg = (Path(val('rviz_config')).expanduser().resolve() if val('rviz_config')
           else Path(get_package_share_directory('smm_viz_tools')) / 'rviz/smm_gazebo_control.rviz')
    defaults = (Path(val('controller_defaults_yaml')).expanduser().resolve()
                if val('controller_defaults_yaml') else
                Path(get_package_share_directory('smm_controllers')) / 'config/controller_defaults.yaml')
    require(defaults.is_file(), f'Controller config missing: {defaults}')
    out.mkdir(parents=True, exist_ok=False)
    rviz = out / 'm10_demo.rviz'
    make_rviz(cfg, rviz, show_tcp, show_force, visualization_point)
    anchor=('modeled sphere force point, from measured TCP and screened ellipsoid; '
            'arrow tip at contact_point' if use_contact else 'analytical TCP; arrow tip at TCP')
    point_helper=task/'massage_contact_point_tf.py'
    if use_contact:
        require(point_helper.is_file(),f'Missing contact-point TF node: {point_helper}')
    (out / 'm10_inputs.json').write_text(json.dumps({
        'plan': str(plan), 'urdf_sha256': sha(urdf), 'manifest_sha256': sha(manifest),
        'approach_plan_sha256': sha(plan / 'approach_plan.json'),
        'synthesis_data_dir': str(data),
        'synthesis_yaml_sha256': {str(p.relative_to(data)): sha(p) for p in
                                  sorted(data.glob('*.yaml'))},
        'controller_defaults_sha256': sha(defaults), 'joint_names': names,
        'home_q_rad': home, 'start_mode':mode, 'normal_force_N': force, 'stroke_duration_s': duration,
        'visualize_tcp_path':show_tcp, 'visualize_contact_force':show_force,
        'force_arrow_scale_m_per_N':arrow_scale,'force_arrow_spacing_m':arrow_spacing,
        'visualization_point':visualization_point, 'visualization_pose_topic':pose_topic,
        'force_arrow_anchor':anchor+'; points in robot-on-environment direction',
        'contact_point_tf': 'world -> contact_point' if use_contact else None,
        'force_arrow_source':CONTACT_WRENCH,
        'metrics_rate_Hz': rate, 'metric_frame': 'world', 'reference_point': 'analytical TCP',
        'mass_matrix_representation': val('mass_matrix_representation'),
        'body_frame_selection': val('body_frame_selection'),
        'display_scales': dict(kinematic=scales[0], dynamic=scales[1]),
        'execute_task': truth('execute_task'),
        'note': 'Display scales are not applied to raw metrics; CSV timestamps are metric publication stamps.'
    }, indent=2) + '\n')

    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(base / 'launch/spawn_smm_gazebo_control_with_rviz.launch.py')),
        launch_arguments={
            'controller_type': 'cartesian_robust_impedance',
            'run_synthesis': 'false', 'data_dir': str(data),
            'xacro_path': val('xacro_path'), 'world': m['runtime_sdf'],
            'initial_joint_positions': json.dumps(home), 'activate_controller': 'true',
            'controller_defaults_yaml': str(defaults),
            'start_k3d40_force_pipeline': 'true', 'k3d40_force_sign': '1.0',
            'k3d40_raw_to_sensor_matrix': '1,0,0,0,0,1,0,-1,0',
            'fixed_frame': 'world', 'start_rqt_plot': 'false',
            'start_rviz': 'true', 'rviz_config': str(rviz),
            'start_desired_tcp_marker': 'true', 'start_jacobian_condition_marker': 'true',
            # We launch both metric pipelines ourselves with the ordered joint stream.
            'start_ellipsoid_viz': 'false',
            'start_executed_tcp_path':'false' if use_contact else val('visualize_tcp_path'),
        }.items())

    relay = ExecuteProcess(cmd=[sys.executable, '-u', str(helper), 'relay',
                                '--data-dir', str(data), '--out', str(out),
                                '--rate', str(rate), '--kin-scale', str(scales[0]),
                                '--dyn-scale', str(scales[1])],
                           name='m10_metrics_relay', cwd=str(task), output='screen')
    common = dict(use_sim_time=True, yaml_base_dir=str(data), joint_cmd_topic=JOINTS,
                  frame_id='world', publish_translational=True, publish_rotational=False)
    kin = Node(package='smm_metrics', executable='smm_kinematic_manipulability_ndof_node',
               name='m10_kinematic_metrics', output='screen',
               parameters=[common, {'output_topic_trans': KIN}])
    dyn = Node(package='smm_metrics', executable='smm_dynamic_manipulability_ndof_node',
               name='m10_dynamic_metrics', output='screen',
               parameters=[common, {'output_topic_trans': DYN,
                  'mass_matrix_representation': val('mass_matrix_representation'),
                  'body_frame_selection': val('body_frame_selection')}])

    def visualizer(kind, rgb):
        return Node(package='smm_viz_tools', executable='smm_ellipsoid_ndof_viz_node',
                    name='m10_' + kind + '_viz', output='screen', parameters=[{
                        'use_sim_time': True,
                        'input_topic': '/massage/metrics/' + kind + '_display',
                        'ellipsoid_topic': '/smm_viz/massage_' + kind + '_ellipsoid',
                        'axes_topic': '/smm_viz/massage_' + kind + '_axes',
                        'marker_namespace': 'massage_' + kind + '_ellipsoid',
                        'axes_namespace': 'massage_' + kind + '_axes',
                        'ellipsoid_color_r': rgb[0], 'ellipsoid_color_g': rgb[1],
                        'ellipsoid_color_b': rgb[2], 'ellipsoid_alpha': .23,
                        'axis_shaft_diameter': .006, 'axis_head_diameter': .012,
                        'axis_head_length': .018}])
    vk, vd = visualizer('kinematic', (.87, .52, .15)), visualizer('dynamic', (.15, .55, .85))
    cmd = [sys.executable, '-u', str(helper), 'gate', '--timeout', str(timeout), '--',
           str(executor), '--plan-dir', str(plan), '--urdf', str(urdf), '--sdf', str(sdf),
           '--runtime-manifest', str(manifest), '--normal-force', str(force),
           '--tangential-force-limit', '10.0', '--normal-peak-headroom', '3.5',
           '--stroke-duration', str(duration), '--recovery-timeout', '5.0',
           '--out', str(out), '--plot']
    cmd+=['--start-mode',mode]
    viz_nodes=[]
    if use_contact:
        # Keep the generic spawn and both generic C++ visualization nodes intact.
        # A separate, read-only process produces the new pose and dynamic TF.
        viz_nodes.append(ExecuteProcess(
            cmd=[sys.executable,'-u',str(point_helper),'--contact-plan',str(cp_path),
                 '--manifest',str(manifest),'--rate','100'],
            cwd=str(task),name='massage_contact_point_tf',output='screen'))
        if show_tcp:
            viz_nodes.append(Node(
                package='smm_viz_tools',executable='smm_executed_tcp_path_marker_node',
                name='smm_executed_tcp_path_marker_node',output='screen',parameters=[{
                    'use_sim_time':True,'input_topic':pose_topic,'marker_topic':TCP_PATH,
                    'frame_id':'world','marker_namespace':'executed_tcp_path',
                    'sample_rate_hz':50.0,'publish_rate_hz':10.0,
                    'min_distance_m':.0002,'max_points':20000,'line_width_m':.003,
                    'show_points':False,'color_rgba':[0.,.8,1.,1.]}]))
    if show_force:
        cmd.append('--visualize-contact-force')
        viz_nodes.append(Node(
            package='smm_viz_tools',executable='smm_tcp_force_path_marker_node',
            name='smm_tcp_force_path_marker_node',output='screen',parameters=[{
                'use_sim_time':True,'pose_topic':pose_topic,
                'wrench_topic':CONTACT_WRENCH,'marker_topic':FORCE_PATH,'frame_id':'world',
                'force_sign':-1.0,'force_scale_m_per_N':arrow_scale,'min_distance_m':arrow_spacing,
                'tip_at_tcp':True,'max_pose_skew_s':.05,'max_force_age_s':.10,
                'live_timeout_s':.25,'publish_rate_hz':10.0,'max_arrows':500,
                'color_rgba':[1.,.55,.1,.95]}]))
    if truth('execute_task'):
        cmd.append('--execute')
    gate = ExecuteProcess(cmd=cmd, name='m10_massage_task', cwd=str(task), output='screen')

    def task_exit(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='M09 completed; Gazebo and RViz remain open. Ctrl+C to stop the demo.')]
        return [LogInfo(msg=f'M09/gate exited with code {event.returncode}; stopping demo.'),
                EmitEvent(event=Shutdown(reason='Massage task/preflight failed'))]

    def pipeline_exit(event, context):
        return [EmitEvent(event=Shutdown(reason='M10 metric/relay process exited; stopping demo'))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=task_exit))]
    handlers += [RegisterEventHandler(OnProcessExit(target_action=p, on_exit=pipeline_exit))
                 for p in (relay, kin, dyn, vk, vd)]
    plugin_dir = str(Path(m['plugin']).parent)
    return [*handlers, SetEnvironmentVariable(
                name='GZ_SIM_SYSTEM_PLUGIN_PATH',
                value=plugin_dir + os.pathsep + os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')),
            GroupAction(actions=[include], scoped=True), relay, kin, dyn, vk, vd, *viz_nodes, gate]


def generate_launch_description():
    root = Path.home() / 'ros2_ws/src/smm_class_pkgs'
    task = root / 'smm_control/smm_gazebo_sim/tasks/massage'
    args = {
        'task_dir': str(task),
        'data_dir': str(root / 'smm_data/synthesis/yaml'),
        'xacro_path': 'urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro',
        'plan_dir': 'results/approach_plan_mesh_ode',
        'urdf': 'results/model/robot.urdf',
        'planning_sdf': '../../worlds/smm_interaction_massage_mesh.sdf',
        'runtime_manifest': '../../worlds/smm_interaction_massage_compliant.manifest.json',
        'out': 'results/m10_demo',
        'normal_force': '5.0', 'stroke_duration': '20.0',
        'execute_task': 'false', 'start_mode':'home',
        'visualize_tcp_path':'true','visualize_contact_force':'true',
        'visualization_point':'contact_point',
        'force_arrow_scale':'0.015','force_arrow_spacing':'0.005',
        'metrics_rate': '20.0', 'kinematic_display_scale': '1.0', 'dynamic_display_scale': '0.1',
        'mass_matrix_representation': 'body', 'body_frame_selection': 'com',
        'startup_timeout': '120.0', 'rviz_config': '', 'controller_defaults_yaml': '',
    }
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in args.items()],
                              OpaqueFunction(function=setup)])
