from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
    OpaqueFunction,
    SetEnvironmentVariable,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import math
import os
import xml.etree.ElementTree as ET
import subprocess
import yaml


def as_bool(value):
    return str(value).strip().lower() in ["true", "1", "yes", "on"]


def parse_float_list_csv(text):
    return [float(x.strip()) for x in str(text).split(",") if x.strip()]

def controller_runtime_name(controller_type):
    """
    Return the runtime controller node/name used by controller_manager.

    Joint-space controllers are loaded as:
      smm_joint_controller

    Cartesian-space controllers are loaded as:
      smm_cartesian_controller
    """

    if controller_type.startswith("cartesian_"):
        return "smm_cartesian_controller"

    return "smm_joint_controller"


def validate_initial_configuration(robot_urdf, joint_names, positions):
    """Confirm model limits and generated initial-value tags before spawning."""
    root = ET.fromstring(robot_urdf)
    physical_joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    control_systems = root.findall("./ros2_control[@name='SMMGazeboSystem']")
    if len(control_systems) != 1:
        raise RuntimeError("Expected exactly one SMMGazeboSystem ros2_control block.")
    control_joints = {
        joint.attrib["name"]: joint for joint in control_systems[0].findall("joint")
    }

    for name, position in zip(joint_names, positions):
        joint = physical_joints.get(name)
        control_joint = control_joints.get(name)
        if joint is None or control_joint is None:
            raise RuntimeError(f"Initial configuration: joint {name} missing from URDF.")

        joint_type = joint.get("type")
        if joint_type in ("revolute", "prismatic"):
            limit = joint.find("limit")
            if limit is None:
                raise RuntimeError(f"{name}: no URDF position limits.")
            try:
                lower = float(limit.attrib["lower"])
                upper = float(limit.attrib["upper"])
            except (KeyError, ValueError) as exc:
                raise RuntimeError(f"{name}: invalid URDF position limits.") from exc
            if not (math.isfinite(lower) and math.isfinite(upper)
                    and lower <= position <= upper):
                raise RuntimeError(
                    f"{name}: initial position {position} outside limits [{lower}, {upper}]."
                )
        elif joint_type != "continuous":
            raise RuntimeError(f"{name}: unsupported active joint type {joint_type!r}.")

        initial_value = control_joint.find(
            "./state_interface[@name='position']/param[@name='initial_value']"
        )
        if initial_value is None or float(initial_value.text) != position:
            raise RuntimeError(f"{name}: wrong or missing ros2_control initial_value.")

    print("[spawn_smm_gazebo_control] Initial configuration verified against expanded URDF:")
    for name, position in zip(joint_names, positions):
        print(f"  {name}: {position}")


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("smm_gazebo_sim")
    smm_synthesis_share = get_package_share_directory("smm_synthesis")
    smm_synthesis_parent = os.path.dirname(smm_synthesis_share)

    run_synthesis = as_bool(LaunchConfiguration("run_synthesis").perform(context))
    initial_joint_positions_arg = LaunchConfiguration(
        "initial_joint_positions"
    ).perform(context)
    activate_controller = as_bool(
        LaunchConfiguration("activate_controller").perform(context)
    )
    xacro_path = LaunchConfiguration("xacro_path").perform(context)
    robot_name = LaunchConfiguration("robot_name").perform(context)
    controller_type = LaunchConfiguration("controller_type").perform(context)
    data_dir = LaunchConfiguration("data_dir").perform(context)
    start_rqt_plot = as_bool(LaunchConfiguration("start_rqt_plot").perform(context))
    controller_defaults_yaml = LaunchConfiguration("controller_defaults_yaml").perform(context)

    # K3D40 simulated force-sensing pipeline.
    # This belongs in the spawn/control launch, not in the external test launch,
    # because the sensor pipeline must exist whenever Gazebo contact or an
    # ApplyLinkWrench test creates interaction forces.
    start_k3d40_force_pipeline = as_bool(
        LaunchConfiguration("start_k3d40_force_pipeline").perform(context)
    )
    k3d40_raw_topic = LaunchConfiguration("k3d40_raw_topic").perform(context)
    external_wrench_topic = LaunchConfiguration("external_wrench_topic").perform(context)
    k3d40_sensor_frame = LaunchConfiguration("k3d40_sensor_frame").perform(context)
    fixed_frame = LaunchConfiguration("fixed_frame").perform(context)
    k3d40_force_sign = float(LaunchConfiguration("k3d40_force_sign").perform(context))
    k3d40_force_deadband = float(
        LaunchConfiguration("k3d40_force_deadband").perform(context)
    )
    k3d40_force_limit = float(LaunchConfiguration("k3d40_force_limit").perform(context))
    k3d40_subtract_initial_bias = as_bool(
        LaunchConfiguration("k3d40_subtract_initial_bias").perform(context)
    )
    k3d40_bias_sample_count = int(
        LaunchConfiguration("k3d40_bias_sample_count").perform(context)
    )
    k3d40_raw_to_sensor_matrix = parse_float_list_csv(
        LaunchConfiguration("k3d40_raw_to_sensor_matrix").perform(context)
    )
    if len(k3d40_raw_to_sensor_matrix) != 9:
        raise RuntimeError(
            "k3d40_raw_to_sensor_matrix must contain exactly 9 comma-separated values."
        )
    # Resolve world file. Allows:
    #   world:=/absolute/path/to/world.sdf
    #   world:=smm_empty_world.sdf
    #   world:=worlds/smm_empty_world.sdf
    world_arg = LaunchConfiguration("world").perform(context)

    if not os.path.isabs(world_arg):
        expanded_world = os.path.expanduser(world_arg)

        if os.path.isabs(expanded_world):
            world = expanded_world
        else:
            candidate_1 = os.path.join(pkg_share, "worlds", expanded_world)
            candidate_2 = os.path.join(pkg_share, expanded_world)

            if os.path.exists(candidate_1):
                world = candidate_1
            else:
                world = candidate_2
    else:
        world = os.path.expanduser(world_arg)

    if not os.path.exists(world):
        raise RuntimeError(
            "[spawn_smm_gazebo_control] Gazebo world file not found:\n"
            f"  requested: {world_arg}\n"
            f"  resolved:  {world}"
        )

    data_dir = os.path.expanduser(data_dir)
    controller_defaults_yaml = os.path.expanduser(controller_defaults_yaml)
    os.makedirs(data_dir, exist_ok=True)

    # Resolve xacro path for both synthesis and robot_description.
    # Must sequence:
    #   run synthesis
    #   read active_joint_names.yaml
    #   generate ros2_control files
    #   evaluate xacro robot_description
    #   start Gazebo
    xacro_path = os.path.expanduser(xacro_path)

    if not os.path.isabs(xacro_path):
        xacro_path_abs = os.path.join(smm_synthesis_share, xacro_path)
    else:
        xacro_path_abs = xacro_path

    xacro_path_abs = os.path.abspath(xacro_path_abs)

    if not os.path.exists(xacro_path_abs):
        raise RuntimeError(
            "[spawn_smm_gazebo_control] xacro_path not found:\n"
            f"  input:    {xacro_path}\n"
            f"  resolved: {xacro_path_abs}"
        )

    if run_synthesis:
        print("[spawn_smm_gazebo_control] Running headless SMM synthesis first:")
        print(f"  data_dir:   {data_dir}")
        print(f"  xacro_path: {xacro_path_abs}")

        subprocess.run(
            [
                "ros2",
                "launch",
                "smm_synthesis",
                "master_synthesis_ndof.launch.py",
                "headless:=true",
                f"data_dir:={data_dir}",
                f"xacro_path:={xacro_path_abs}",
            ],
            check=True,
        )

        print("[spawn_smm_gazebo_control] Headless synthesis finished.")
    else:
        print("[spawn_smm_gazebo_control] run_synthesis=false. Using existing synthesis YAML files.")

    active_joint_names_yaml = os.path.join(data_dir, "active_joint_names.yaml")
    generated_control_xacro = os.path.join(data_dir, "generated_gz_ros2_control.xacro")
    generated_controller_yaml = os.path.join(data_dir, "generated_smm_controllers.yaml")

    valid_controller_types = [
        "position",
        "velocity",
        "effort",
        "joint_pd_effort",
        "pd_gravity",
        "joint_inverse_dynamics",
        "cartesian_pd_gravity",
        "cartesian_pose_pd_gravity",
        "cartesian_inv_dyn",
        "cartesian_robust_inv_dyn",
        "cartesian_robust_adaptive_inv_dyn",
        "cartesian_robust_impedance",
    ]

    if controller_type not in valid_controller_types:
        raise RuntimeError(
            f"Invalid controller_type='{controller_type}'. "
            f"Allowed values: {', '.join(valid_controller_types)}."
        )

    selected_controller_name = controller_runtime_name(controller_type)

    if not os.path.exists(active_joint_names_yaml):
        raise RuntimeError(
            "[spawn_smm_gazebo_control] active_joint_names.yaml not found:\n"
            f"  {active_joint_names_yaml}\n"
            "Run master_synthesis_ndof.launch.py first."
        )

    with open(active_joint_names_yaml, "r") as f:
        active_joint_data = yaml.safe_load(f)

    active_joint_names = active_joint_data.get("active_joint_names", [])

    if not active_joint_names:
        raise RuntimeError(
            "[spawn_smm_gazebo_control] active_joint_names.yaml contains no active joints."
        )

    dof = len(active_joint_names)

    generator_script = os.path.join(
        pkg_share,
        "..",
        "..",
        "lib",
        "smm_gazebo_sim",
        "generate_smm_gazebo_control_files.py",
    )
    generator_script = os.path.abspath(generator_script)

    if not os.path.exists(controller_defaults_yaml):
        raise RuntimeError(
            "[spawn_smm_gazebo_control] controller_defaults_yaml not found:\n"
            f"  {controller_defaults_yaml}"
        )

    subprocess.run(
        [
            generator_script,
            "--active-joint-names-yaml",
            active_joint_names_yaml,
            "--output-control-xacro",
            generated_control_xacro,
            "--output-controller-yaml",
            generated_controller_yaml,
            "--controller-type",
            controller_type,
            "--update-rate",
            "1000",
            "--controller-defaults-yaml",
            controller_defaults_yaml,
            "--initial-joint-positions",
            initial_joint_positions_arg,
        ],
        check=True,
    )

    print("[spawn_smm_gazebo_control] Runtime controller selection:")
    print(f"  controller_type: {controller_type}")
    print(f"  controller_name: {selected_controller_name}")
    print(f"  initial_joint_positions: {initial_joint_positions_arg}")
    print(f"  activate_controller: {activate_controller}")
    print("[spawn_smm_gazebo_control] Gazebo world:")
    print(f"  {world}")

    if start_k3d40_force_pipeline:
        print("[spawn_smm_gazebo_control] K3D40 force pipeline enabled:")
        print(f"  raw topic:         {k3d40_raw_topic}")
        print(f"  external topic:    {external_wrench_topic}")
        print(f"  sensor frame:      {k3d40_sensor_frame}")
        print(f"  fixed frame:       {fixed_frame}")
        print(f"  force sign:        {k3d40_force_sign}")
        print(f"  force deadband:    {k3d40_force_deadband}")
        print(f"  force limit:       {k3d40_force_limit}")
        print(f"  subtract bias:     {k3d40_subtract_initial_bias}")
        print(f"  bias samples:      {k3d40_bias_sample_count}")
    else:
        print("[spawn_smm_gazebo_control] K3D40 force pipeline disabled.")

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            smm_synthesis_parent,
            ":",
            smm_synthesis_share,
            ":",
            pkg_share,
        ],
    )

    set_gz_plugin_path = SetEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=[
            "/opt/ros/kilted/lib",
            ":",
            "/opt/ros/kilted/opt/gz_sim_vendor/lib",
            ":",
            "/opt/ros/kilted/opt/gz_sim_vendor/lib/gz-sim-9/plugins",
        ],
    )

    # The generator has already validated type, number and finiteness of values.
    initial_joint_positions = yaml.safe_load(initial_joint_positions_arg)
    # SMM_UNCERTAINTY_HARNESS_V1
    uncertainty_case = os.environ.get("SMM_UNCERTAINTY_CASE")
    uncertainty_tool = os.environ.get("SMM_UNCERTAINTY_TOOL")
    if uncertainty_case and not (uncertainty_tool and initial_joint_positions):
        raise RuntimeError("Uncertainty requires SMM_UNCERTAINTY_TOOL and explicit initial_joint_positions")
    if initial_joint_positions:
        # Expand once and use this exact XML for both checking and spawning.
        # This checks joint bounds, not workspace collision or tracking.
        robot_urdf = subprocess.run(
            [
                "xacro",
                xacro_path_abs,
                "use_gz_ros2_control:=true",
                f"gz_ros2_control_xacro:={generated_control_xacro}",
            ],
            check=True,
            stdout=subprocess.PIPE,
            text=True,
        ).stdout
        validate_initial_configuration(
            robot_urdf, active_joint_names, initial_joint_positions
        )
        if uncertainty_case:
            import sys
            robot_urdf = subprocess.run(
                [sys.executable, uncertainty_tool, "plant", "--case", uncertainty_case,
                 "--world", world, "--data-dir", data_dir, "--robot-name", robot_name],
                input=robot_urdf, text=True, stdout=subprocess.PIPE, check=True,
            ).stdout
        robot_description = ParameterValue(robot_urdf, value_type=str)
    else:
        robot_description = ParameterValue(
            Command(
                [
                    "xacro",
                    " ",
                    xacro_path_abs,
                    " ",
                    "use_gz_ros2_control:=true",
                    " ",
                    "gz_ros2_control_xacro:=",
                    generated_control_xacro,
                ]
            ),
            value_type=str,
        )

    gz_sim = ExecuteProcess(
        cmd=[
            "gz",
            "sim",
            "-r",
            world,
        ],
        output="screen",
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_smm",
                output="screen",
                arguments=[
                    "-name",
                    robot_name,
                    "-topic",
                    "robot_description",
                    "-x",
                    "0.0",
                    "-y",
                    "0.0",
                    "-z",
                    "0.0",
                ],
            )
        ],
    )

    spawn_joint_state_broadcaster = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/controller_manager",
                ],
                output="screen",
            )
        ],
    )

    smm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name=f"spawner_{selected_controller_name}",
        arguments=[
            selected_controller_name,
            "--controller-manager",
            "/controller_manager",
        ] + ([] if activate_controller else ["--inactive"]),
        output="screen",
    )

    spawn_smm_controller = TimerAction(
        period=9.0,
        actions=[
            smm_controller_spawner
        ],
    )

    k3d40_bridge_argument = (
        f"{k3d40_raw_topic}@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench"
    )

    k3d40_raw_wrench_bridge = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            k3d40_bridge_argument,
        ],
        output="screen",
    )

    k3d40_wrench_transform_node = Node(
        package="smm_gazebo_sim",
        executable="k3d40_wrench_transform_node.py",
        name="k3d40_wrench_transform_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_topic": k3d40_raw_topic,
                "output_topic": external_wrench_topic,
                "fixed_frame": fixed_frame,
                "sensor_frame": k3d40_sensor_frame,
                "force_sign": k3d40_force_sign,
                "force_deadband": k3d40_force_deadband,
                "force_limit": k3d40_force_limit,
                "subtract_initial_bias": k3d40_subtract_initial_bias,
                "bias_sample_count": k3d40_bias_sample_count,
                "raw_to_sensor_matrix": k3d40_raw_to_sensor_matrix,
            }
        ],
    )

    # Start after robot spawn and shortly before the main controller.
    # The bridge and transform node are part of the robot/sensor simulation,
    # not part of the external wrench test launcher.
    k3d40_force_pipeline = TimerAction(
        period=7.0,
        actions=[
            k3d40_raw_wrench_bridge,
            k3d40_wrench_transform_node,
        ],
    )

    position_error_topics = [
        f"/{selected_controller_name}/q_error_{i}/data"
        for i in range(dof)
    ]

    rqt_plot_error_state = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "rqt_plot",
            "rqt_plot",
            *position_error_topics,
        ],
        output="screen",
    )

    start_rqt_after_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=smm_controller_spawner,
            on_exit=[rqt_plot_error_state],
        )
    )

    actions = [
        set_gz_resource_path,
        set_gz_plugin_path,
        gz_sim,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        spawn_joint_state_broadcaster,
        spawn_smm_controller,
    ]

    if start_k3d40_force_pipeline:
        actions.append(k3d40_force_pipeline)

    # Joint-space q_error_i plotting is mainly useful for joint-space controllers.
    # Cartesian controllers publish Cartesian error separately:
    #   /smm_cartesian_controller/cartesian_error_state
    if start_rqt_plot and controller_type in [
        "joint_pd_effort",
        "pd_gravity",
        "joint_inverse_dynamics",
    ]:
        actions.append(start_rqt_after_controller)

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory("smm_gazebo_sim")

    default_world = os.path.join(
        pkg_share,
        "worlds",
        "smm_empty_world.sdf",
    )

    default_xacro = os.path.expanduser(
        "~/ros2_ws/src/smm_class_pkgs/smm_synthesis/urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro"
    )

    default_data_dir = os.path.expanduser(
        "~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml"
    )

    default_controller_defaults_yaml = os.path.join(
        get_package_share_directory("smm_controllers"),
        "config",
        "controller_defaults.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "run_synthesis",
                default_value="true",
                description=(
                    "If true, run smm_synthesis/master_synthesis_ndof.launch.py in "
                    "headless mode before generating ros2_control files and starting Gazebo."
                ),
            ),
            DeclareLaunchArgument(
                "initial_joint_positions",
                default_value="[]",
                description=(
                    "Optional YAML list of initial positions in synthesis joint order "
                    "(rad for revolute, m for prismatic). [] preserves default behavior."
                ),
            ),
            DeclareLaunchArgument(
                "activate_controller",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "If false, configure the selected controller but leave it inactive "
                    "for manual activation after verification."
                ),
            ),
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description=(
                    "Gazebo Sim world SDF file. Can be an absolute path, a file "
                    "inside smm_gazebo_sim/worlds, or a path relative to smm_gazebo_sim share."
                ),
            ),
            DeclareLaunchArgument(
                "xacro_path",
                default_value=default_xacro,
                description="Absolute path or smm_synthesis-share-relative path to the SMM Xacro file.",
            ),
            DeclareLaunchArgument(
                "robot_name",
                default_value="smm",
                description="Gazebo entity name.",
            ),
            DeclareLaunchArgument(
                "data_dir",
                default_value=default_data_dir,
                description=(
                    "Directory containing active_joint_names.yaml and generated "
                    "runtime control files."
                ),
            ),
            DeclareLaunchArgument(
                "controller_type",
                default_value="position",
                description=(
                    "Controller type: position, velocity, effort, joint_pd_effort, "
                    "pd_gravity, joint_inverse_dynamics, cartesian_pd_gravity, "
                    "cartesian_pose_pd_gravity, cartesian_inv_dyn, "
                    "cartesian_robust_inv_dyn, cartesian_robust_adaptive_inv_dyn, "
                    "cartesian_robust_impedance."
                ),
            ),
            DeclareLaunchArgument(
                "start_rqt_plot",
                default_value="true",
                description=(
                    "Start rqt_plot automatically for joint-space q_error_i topics. "
                    "Mainly intended for joint-space controllers."
                ),
            ),
            DeclareLaunchArgument(
                "controller_defaults_yaml",
                default_value=default_controller_defaults_yaml,
                description="YAML file containing default parameters for SMM controllers.",
            ),

            # K3D40 simulated force-sensing pipeline.
            DeclareLaunchArgument(
                "start_k3d40_force_pipeline",
                default_value="true",
                description=(
                    "Start the simulated K3D40 force-sensing pipeline: "
                    "Gazebo raw wrench bridge + TF-based transform node."
                ),
            ),
            DeclareLaunchArgument(
                "k3d40_raw_topic",
                default_value="/smm/k3d40_force_sensor_sim/raw_wrench",
                description="Gazebo/ROS raw simulated K3D40 wrench topic.",
            ),
            DeclareLaunchArgument(
                "external_wrench_topic",
                default_value="/smm_cartesian_controller/external_wrench",
                description="Controller-ready external wrench topic.",
            ),
            DeclareLaunchArgument(
                "k3d40_sensor_frame",
                default_value="force_sensor_meas_frame",
                description="K3D40 measurement frame in robot_state_publisher TF.",
            ),
            DeclareLaunchArgument(
                "fixed_frame",
                default_value="world",
                description="Spatial/controller fixed frame.",
            ),
            DeclareLaunchArgument(
                "k3d40_force_sign",
                default_value="1.0",
                description="Force sign correction. Use -1.0 if sensor convention is opposite.",
            ),
            DeclareLaunchArgument(
                "k3d40_force_deadband",
                default_value="0.05",
                description="Force deadband after tare, in N.",
            ),
            DeclareLaunchArgument(
                "k3d40_force_limit",
                default_value="50.0",
                description="K3D40 force clamp, in N.",
            ),
            DeclareLaunchArgument(
                "k3d40_subtract_initial_bias",
                default_value="true",
                description="Subtract initial force bias/tare.",
            ),
            DeclareLaunchArgument(
                "k3d40_bias_sample_count",
                default_value="100",
                description="Number of initial samples used for K3D40 tare.",
            ),

            DeclareLaunchArgument(
                "k3d40_raw_to_sensor_matrix",
                default_value="1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0",
                description=(
                    "Row-major 3x3 matrix mapping raw Gazebo/K3D40 force axes to "
                    "force_sensor_meas_frame axes."
                ),
            ),

            OpaqueFunction(function=launch_setup),
        ]
    )


## How to run:
# ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
#   controller_type:=joint_inverse_dynamics \
#   controller_defaults_yaml:=/path/to/my_experiment_params.yaml
#
# ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
#   controller_type:=cartesian_robust_impedance