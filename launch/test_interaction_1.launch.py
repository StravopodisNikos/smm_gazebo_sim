from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration("world").perform(context)
    model = LaunchConfiguration("model").perform(context)
    link = LaunchConfiguration("link").perform(context)

    force_x = LaunchConfiguration("force_x").perform(context)
    force_y = LaunchConfiguration("force_y").perform(context)
    force_z = LaunchConfiguration("force_z").perform(context)

    torque_x = LaunchConfiguration("torque_x").perform(context)
    torque_y = LaunchConfiguration("torque_y").perform(context)
    torque_z = LaunchConfiguration("torque_z").perform(context)

    hold_seconds = LaunchConfiguration("hold_seconds").perform(context)

    scoped_link = f"{model}::{link}"

    gz_wrench_payload = (
        f'entity {{name: "{scoped_link}" type: LINK}} '
        f'wrench {{'
        f'force {{x: {force_x} y: {force_y} z: {force_z}}} '
        f'torque {{x: {torque_x} y: {torque_y} z: {torque_z}}}'
        f'}}'
    )

    gz_clear_payload = f'name: "{scoped_link}" type: LINK'

    print("[test_interaction_1] Physical Gazebo wrench test")
    print("  This launch DOES NOT publish /smm_cartesian_controller/external_wrench.")
    print("  The controller must receive force only through the sensor/bridge/transform pipeline.")
    print(f"  world:  {world}")
    print(f"  target: {scoped_link}")
    print(f"  force:  [{force_x}, {force_y}, {force_z}] N")
    print(f"  torque: [{torque_x}, {torque_y}, {torque_z}] Nm")

    apply_gz_wrench = ExecuteProcess(
        cmd=[
            "gz",
            "topic",
            "-t",
            f"/world/{world}/wrench/persistent",
            "-m",
            "gz.msgs.EntityWrench",
            "-p",
            gz_wrench_payload,
        ],
        output="screen",
    )

    clear_gz_wrench = ExecuteProcess(
        cmd=[
            "gz",
            "topic",
            "-t",
            f"/world/{world}/wrench/clear",
            "-m",
            "gz.msgs.Entity",
            "-p",
            gz_clear_payload,
        ],
        output="screen",
    )

    # Keep this launch alive after the one-shot gz topic command completes.
    # If hold_seconds <= 0, keep running until Ctrl+C.
    hold_process = ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            (
                "echo '[test_interaction_1] Wrench is active.'; "
                "echo '[test_interaction_1] Press Ctrl+C to clear it.'; "
                f"if python3 - <<'PY'\n"
                f"v=float('{hold_seconds}')\n"
                f"raise SystemExit(0 if v > 0 else 1)\n"
                f"PY\n"
                f"then "
                f"  sleep {hold_seconds}; "
                f"  echo '[test_interaction_1] hold_seconds elapsed. Stop this launch with Ctrl+C if needed.'; "
                f"  while true; do sleep 1; done; "
                f"else "
                f"  while true; do sleep 1; done; "
                f"fi"
            ),
        ],
        output="screen",
    )

    cleanup_on_shutdown = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                clear_gz_wrench,
            ]
        )
    )

    return [
        apply_gz_wrench,
        hold_process,
        cleanup_on_shutdown,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="smm_world",
                description="Gazebo world name.",
            ),

            DeclareLaunchArgument(
                "model",
                default_value="smm",
                description="Gazebo model name.",
            ),

            DeclareLaunchArgument(
                "link",
                default_value="tcp_contact_link",
                description=(
                    "Gazebo physical link where the wrench is applied. "
                    "For the new sensing test this should be tcp_contact_link."
                ),
            ),

            DeclareLaunchArgument(
                "force_x",
                default_value="5.0",
                description="Force X in world frame, N.",
            ),

            DeclareLaunchArgument(
                "force_y",
                default_value="0.0",
                description="Force Y in world frame, N.",
            ),

            DeclareLaunchArgument(
                "force_z",
                default_value="0.0",
                description="Force Z in world frame, N.",
            ),

            DeclareLaunchArgument(
                "torque_x",
                default_value="0.0",
                description="Torque X in world frame, Nm.",
            ),

            DeclareLaunchArgument(
                "torque_y",
                default_value="0.0",
                description="Torque Y in world frame, Nm.",
            ),

            DeclareLaunchArgument(
                "torque_z",
                default_value="0.0",
                description="Torque Z in world frame, Nm.",
            ),

            DeclareLaunchArgument(
                "hold_seconds",
                default_value="0.0",
                description=(
                    "How long to keep the wrench active. "
                    "0.0 means keep active until Ctrl+C."
                ),
            ),

            OpaqueFunction(function=launch_setup),
        ]
    )