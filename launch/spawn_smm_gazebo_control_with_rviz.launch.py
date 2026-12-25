from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    """
    Launch Gazebo + ros2_control + RViz for SMM controller validation.

    This launch file wraps spawn_smm_gazebo_control.launch.py and starts RViz
    plus runtime visualization/debug nodes in parallel.

    The base Gazebo/control launch remains responsible for:
      - Gazebo Sim
      - robot_state_publisher
      - robot spawning
      - ros2_control/controller_manager
      - selected SMM controller
      - optional K3D40 simulated force-sensing pipeline

    The K3D40 pipeline is intentionally part of the base spawn/control launch,
    not the external-interaction test launch, because the force-sensing chain
    should exist independently of how the external interaction is generated.

    Interaction force path:
      Gazebo contact / ApplyLinkWrench
        -> simulated K3D40 raw wrench topic
        -> ros_gz_bridge
        -> k3d40_wrench_transform_node
        -> /smm_cartesian_controller/external_wrench

    The raw-to-sensor calibration matrix below corrects the simulated raw
    force-torque sensor axes before the force is rotated through TF into the
    spatial/controller frame.
    """

    smm_gazebo_sim_share = get_package_share_directory("smm_gazebo_sim")
    smm_viz_tools_share = get_package_share_directory("smm_viz_tools")
    smm_controllers_share = get_package_share_directory("smm_controllers")

    gazebo_control_launch = os.path.join(
        smm_gazebo_sim_share,
        "launch",
        "spawn_smm_gazebo_control.launch.py",
    )

    default_rviz_config = os.path.join(
        smm_viz_tools_share,
        "rviz",
        "smm_gazebo_control.rviz",
    )

    default_world = os.path.join(
        smm_gazebo_sim_share,
        "worlds",
        "smm_empty_world.sdf",
    )

    default_controller_defaults_yaml = os.path.join(
        smm_controllers_share,
        "config",
        "controller_defaults.yaml",
    )

    # -------------------------------------------------------------------------
    # Main Gazebo/control arguments forwarded to spawn_smm_gazebo_control.launch.py
    # -------------------------------------------------------------------------

    controller_type_arg = DeclareLaunchArgument(
        "controller_type",
        default_value="joint_inverse_dynamics",
        description=(
            "Controller type: position, velocity, effort, joint_pd_effort, "
            "pd_gravity, joint_inverse_dynamics, cartesian_pd_gravity, "
            "cartesian_pose_pd_gravity, cartesian_inv_dyn, "
            "cartesian_robust_inv_dyn, cartesian_robust_adaptive_inv_dyn, "
            "cartesian_robust_impedance."
        ),
    )

    start_rqt_plot_arg = DeclareLaunchArgument(
        "start_rqt_plot",
        default_value="false",
        description="Forwarded to the Gazebo/control launch file.",
    )

    data_dir_arg = DeclareLaunchArgument(
        "data_dir",
        default_value="/home/nikos/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml",
        description="Live generated synthesis YAML directory.",
    )

    xacro_path_arg = DeclareLaunchArgument(
        "xacro_path",
        default_value="urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro",
        description="SMM xacro path, relative to smm_synthesis share or absolute.",
    )

    run_synthesis_arg = DeclareLaunchArgument(
        "run_synthesis",
        default_value="true",
        description="Run headless synthesis before spawning Gazebo/control.",
    )

    initial_joint_positions_arg = DeclareLaunchArgument(
        "initial_joint_positions",
        default_value="[]",
        description=(
            "Optional YAML list of initial positions in synthesis joint order "
            "(rad for revolute, m for prismatic). [] preserves default behavior."
        ),
    )

    activate_controller_arg = DeclareLaunchArgument(
        "activate_controller",
        default_value="true",
        choices=["true", "false"],
        description="Configure without activating if false.",
    )

    world_arg = DeclareLaunchArgument(
        "world",
        default_value=default_world,
        description=(
            "Gazebo Sim world SDF file. For interaction tests, pass "
            "world:=smm_interaction_massage_test.sdf."
        ),
    )

    robot_name_arg = DeclareLaunchArgument(
        "robot_name",
        default_value="smm",
        description="Gazebo entity name.",
    )

    controller_defaults_yaml_arg = DeclareLaunchArgument(
        "controller_defaults_yaml",
        default_value=default_controller_defaults_yaml,
        description="YAML file containing default controller parameters.",
    )

    start_executed_tcp_path_arg = DeclareLaunchArgument(
        "start_executed_tcp_path",
        default_value="true",
        description="Visualize the executed TCP trajectory in RViz.",
    )

    # -------------------------------------------------------------------------
    # K3D40 simulated force-sensing pipeline arguments forwarded to base launch
    # -------------------------------------------------------------------------

    start_k3d40_force_pipeline_arg = DeclareLaunchArgument(
        "start_k3d40_force_pipeline",
        default_value="true",
        description=(
            "Start simulated K3D40 force pipeline: Gazebo raw wrench bridge "
            "+ TF-based transform node."
        ),
    )

    k3d40_raw_topic_arg = DeclareLaunchArgument(
        "k3d40_raw_topic",
        default_value="/smm/k3d40_force_sensor_sim/raw_wrench",
        description="Gazebo/ROS raw simulated K3D40 wrench topic.",
    )

    external_wrench_topic_arg = DeclareLaunchArgument(
        "external_wrench_topic",
        default_value="/smm_cartesian_controller/external_wrench",
        description="Controller-ready external wrench topic.",
    )

    k3d40_sensor_frame_arg = DeclareLaunchArgument(
        "k3d40_sensor_frame",
        default_value="force_sensor_meas_frame",
        description="K3D40 measurement frame in robot_state_publisher TF.",
    )

    fixed_frame_arg = DeclareLaunchArgument(
        "fixed_frame",
        default_value="world",
        description="Spatial/controller fixed frame.",
    )

    k3d40_force_sign_arg = DeclareLaunchArgument(
        "k3d40_force_sign",
        default_value="1.0",
        description="Scalar force sign correction. Use -1.0 if convention is opposite.",
    )

    k3d40_force_deadband_arg = DeclareLaunchArgument(
        "k3d40_force_deadband",
        default_value="0.05",
        description="Force deadband after tare, in N.",
    )

    k3d40_force_limit_arg = DeclareLaunchArgument(
        "k3d40_force_limit",
        default_value="50.0",
        description="K3D40 force clamp, in N.",
    )

    k3d40_subtract_initial_bias_arg = DeclareLaunchArgument(
        "k3d40_subtract_initial_bias",
        default_value="true",
        description="Subtract initial force bias/tare.",
    )

    k3d40_bias_sample_count_arg = DeclareLaunchArgument(
        "k3d40_bias_sample_count",
        default_value="100",
        description="Number of initial samples used for K3D40 tare.",
    )

    k3d40_raw_to_sensor_matrix_arg = DeclareLaunchArgument(
        "k3d40_raw_to_sensor_matrix",
        default_value="1,0,0,0,0,1,0,-1,0",
        description=(
            "Row-major 3x3 matrix mapping raw Gazebo/K3D40 force axes to "
            "force_sensor_meas_frame axes. Current calibrated simulation mapping: "
            "[1,0,0; 0,0,1; 0,-1,0]."
        ),
    )

    # -------------------------------------------------------------------------
    # RViz / visualization arguments
    # -------------------------------------------------------------------------

    start_rviz_arg = DeclareLaunchArgument(
        "start_rviz",
        default_value="true",
        description="Start RViz together with Gazebo.",
    )

    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz_config,
        description="RViz configuration file.",
    )

    start_desired_tcp_marker_arg = DeclareLaunchArgument(
        "start_desired_tcp_marker",
        default_value="true",
        description="Start desired TCP Cartesian position marker visualizer.",
    )

    start_jacobian_condition_marker_arg = DeclareLaunchArgument(
        "start_jacobian_condition_marker",
        default_value="true",
        description="Start RViz marker node for Jacobian condition number visualization.",
    )

    start_ellipsoid_viz_arg = DeclareLaunchArgument(
        "start_ellipsoid_viz",
        default_value="true",
        description="Start runtime manipulability ellipsoid visualization.",
    )

    ellipsoid_type_arg = DeclareLaunchArgument(
        "ellipsoid_type",
        default_value="kinematic",
        description="Ellipsoid type to visualize. Default: kinematic.",
    )

    show_kinematic_trans_ellipsoid_arg = DeclareLaunchArgument(
        "show_kinematic_trans_ellipsoid",
        default_value="true",
        description="Show translational kinematic manipulability ellipsoid.",
    )

    show_kinematic_rot_ellipsoid_arg = DeclareLaunchArgument(
        "show_kinematic_rot_ellipsoid",
        default_value="false",
        description="Show rotational kinematic manipulability ellipsoid.",
    )

    ellipsoid_frame_id_arg = DeclareLaunchArgument(
        "ellipsoid_frame_id",
        default_value="base_plate",
        description="Frame id for manipulability ellipsoid markers.",
    )

    # -------------------------------------------------------------------------
    # Include base Gazebo/control launch
    # -------------------------------------------------------------------------

    gazebo_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_control_launch),
        launch_arguments={
            "controller_type": LaunchConfiguration("controller_type"),
            "start_rqt_plot": LaunchConfiguration("start_rqt_plot"),
            "data_dir": LaunchConfiguration("data_dir"),
            "xacro_path": LaunchConfiguration("xacro_path"),
            "run_synthesis": LaunchConfiguration("run_synthesis"),
            "initial_joint_positions": LaunchConfiguration("initial_joint_positions"),
            "activate_controller": LaunchConfiguration("activate_controller"),
            "world": LaunchConfiguration("world"),
            "robot_name": LaunchConfiguration("robot_name"),
            "controller_defaults_yaml": LaunchConfiguration("controller_defaults_yaml"),

            # K3D40 force pipeline forwarded to base launch.
            "start_k3d40_force_pipeline": LaunchConfiguration("start_k3d40_force_pipeline"),
            "k3d40_raw_topic": LaunchConfiguration("k3d40_raw_topic"),
            "external_wrench_topic": LaunchConfiguration("external_wrench_topic"),
            "k3d40_sensor_frame": LaunchConfiguration("k3d40_sensor_frame"),
            "fixed_frame": LaunchConfiguration("fixed_frame"),
            "k3d40_force_sign": LaunchConfiguration("k3d40_force_sign"),
            "k3d40_force_deadband": LaunchConfiguration("k3d40_force_deadband"),
            "k3d40_force_limit": LaunchConfiguration("k3d40_force_limit"),
            "k3d40_subtract_initial_bias": LaunchConfiguration("k3d40_subtract_initial_bias"),
            "k3d40_bias_sample_count": LaunchConfiguration("k3d40_bias_sample_count"),
            "k3d40_raw_to_sensor_matrix": LaunchConfiguration("k3d40_raw_to_sensor_matrix"),
        }.items(),
    )

    # -------------------------------------------------------------------------
    # RViz and visualization nodes
    # -------------------------------------------------------------------------

    rviz = Node(
        condition=IfCondition(LaunchConfiguration("start_rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            LaunchConfiguration("rviz_config"),
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    desired_tcp_marker_node = Node(
        condition=IfCondition(LaunchConfiguration("start_desired_tcp_marker")),
        package="smm_viz_tools",
        executable="desired_tcp_position_marker_node",
        name="desired_tcp_position_marker_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_topic": "/smm_cartesian_controller/desired_cartesian_state",
                "marker_topic": "/smm_viz/desired_cartesian_position_marker",
                "fixed_frame": "world",
                "sphere_diameter": 0.01,
            }
        ],
    )

    jacobian_condition_marker_node = Node(
        condition=IfCondition(LaunchConfiguration("start_jacobian_condition_marker")),
        package="smm_viz_tools",
        executable="jacobian_condition_marker_node",
        name="jacobian_condition_marker_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "condition_topic": "/smm_cartesian_controller/jacobian_condition",
                "pose_topic": "/smm_cartesian_controller/current_cartesian_state",
                "marker_topic": "/smm_viz/jacobian_condition_marker",
                "text_topic": "/smm_viz/jacobian_condition_text",
                "fixed_frame": "world",
                "condition_good": 30.0,
                "condition_bad": 1000.0,
                "marker_scale": 0.045,
                "text_scale": 0.055,
                "z_offset": 0.10,
                "publish_rate": 20.0,
            }
        ],
    )

    executed_tcp_path_marker_node = Node(
        condition=IfCondition(
            LaunchConfiguration("start_executed_tcp_path")
        ),
        package="smm_viz_tools",
        executable="smm_executed_tcp_path_marker_node",
        name="smm_executed_tcp_path_marker_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic":
                "/smm_cartesian_controller/current_cartesian_state",
            "marker_topic": "/smm_viz/executed_tcp_path",
            "frame_id": "world",
            "sample_rate_hz": 50.0,
            "publish_rate_hz": 10.0,
            "min_distance_m": 0.0002,
            "max_points": 20000,
            "line_width_m": 0.003,
            "show_points": False,
            "color_rgba": [0.0, 0.8, 1.0, 1.0],
        }],
    )

    ellipsoid_viz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                smm_gazebo_sim_share,
                "launch",
                "smm_runtime_ellipsoid_viz.launch.py",
            )
        ),
        launch_arguments={
            "start_ellipsoid_viz": LaunchConfiguration("start_ellipsoid_viz"),
            "ellipsoid_type": LaunchConfiguration("ellipsoid_type"),

            # Use the same live YAML directory already used by synthesis/control.
            "yaml_base_dir": LaunchConfiguration("data_dir"),

            # During Gazebo task execution, compute ellipsoids from real joint states.
            "joint_states_topic": "/joint_states",

            "frame_id": LaunchConfiguration("ellipsoid_frame_id"),
            "use_sim_time": "true",

            "show_kinematic_trans_ellipsoid": LaunchConfiguration(
                "show_kinematic_trans_ellipsoid"
            ),
            "show_kinematic_rot_ellipsoid": LaunchConfiguration(
                "show_kinematic_rot_ellipsoid"
            ),

            "kinematic_trans_msg_topic":
                "/smm/kinematic_manipulability_ellipsoid_trans_ndof",
            "kinematic_rot_msg_topic":
                "/smm/kinematic_manipulability_ellipsoid_rot_ndof",

            "kinematic_trans_marker_topic":
                "/smm_viz/kinematic_manipulability_ellipsoid_trans_ndof",
            "kinematic_trans_axes_topic":
                "/smm_viz/kinematic_manipulability_ellipsoid_trans_axes_ndof",

            "kinematic_rot_marker_topic":
                "/smm_viz/kinematic_manipulability_ellipsoid_rot_ndof",
            "kinematic_rot_axes_topic":
                "/smm_viz/kinematic_manipulability_ellipsoid_rot_axes_ndof",
        }.items(),
    )

    return LaunchDescription(
        [
            # Base Gazebo/control args
            controller_type_arg,
            start_rqt_plot_arg,
            data_dir_arg,
            xacro_path_arg,
            run_synthesis_arg,
            initial_joint_positions_arg,
            activate_controller_arg,
            world_arg,
            robot_name_arg,
            controller_defaults_yaml_arg,

            # K3D40 force pipeline args
            start_k3d40_force_pipeline_arg,
            k3d40_raw_topic_arg,
            external_wrench_topic_arg,
            k3d40_sensor_frame_arg,
            fixed_frame_arg,
            k3d40_force_sign_arg,
            k3d40_force_deadband_arg,
            k3d40_force_limit_arg,
            k3d40_subtract_initial_bias_arg,
            k3d40_bias_sample_count_arg,
            k3d40_raw_to_sensor_matrix_arg,

            # RViz / visualization args
            start_rviz_arg,
            rviz_config_arg,
            start_desired_tcp_marker_arg,
            start_jacobian_condition_marker_arg,
            start_ellipsoid_viz_arg,
            ellipsoid_type_arg,
            show_kinematic_trans_ellipsoid_arg,
            show_kinematic_rot_ellipsoid_arg,
            ellipsoid_frame_id_arg,
            start_executed_tcp_path_arg,

            # Actions
            gazebo_control,
            rviz,
            desired_tcp_marker_node,
            jacobian_condition_marker_node,
            ellipsoid_viz_launch,
            executed_tcp_path_marker_node,
        ]
    )