# M10 — integrated compliant massage demonstration (3 DOF)

This is a new top-level launch inside `smm_gazebo_sim`. It reuses the already
validated M09 v4 executor, existing Gazebo/RViz spawn launch, existing
`smm_metrics` nodes and **only** the generic `smm_ellipsoid_ndof_viz_node`
from `smm_viz_tools` (two instances). No controller, synthesis, metric C++
or visualization C++ code is replaced.

## Installation

Extract the archive into the **root** of `smm_gazebo_sim`. It adds:

- `launch/smm_massage_task_demo.launch.py`
- `tasks/massage/massage_demo_runtime.py`
- `tasks/massage/README_M10_demo.md`

The launch locates the task files in the source checkout, as for M09; it does
not need to install or package all generated plans and worlds. The package's
existing launch-directory installation must include the new launch file.
If needed, add appropriate package.xml exec_depend entries for smm_metrics,
smm_viz_tools, rclpy, sensor_msgs, geometry_msgs, rosgraph_msgs and python3-yaml
(if not already present). Rebuild:

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
colcon build --packages-select smm_gazebo_sim --symlink-install
source install/setup.bash

ros2 pkg executables smm_metrics
ros2 pkg executables smm_viz_tools
ros2 launch smm_gazebo_sim smm_massage_task_demo.launch.py --show-args
```

Required installed executables:
`smm_kinematic_manipulability_ndof_node`,
`smm_dynamic_manipulability_ndof_node`, and
`smm_ellipsoid_ndof_viz_node`. The latter is run twice under distinct ROS names.
Existing M09 Python dependencies, Gazebo plugin and validated models are
required. Do not start a second Gazebo or separate joint-state/metric publisher.
If the existing RViz wrapper's arguments changed locally, check
`ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py --show-args`.

## Start with the existing verified anatomy

The example uses `results/approach_plan_mesh_ode` (the user's previously passing
plan), `results/model/robot.urdf`, the original screened mesh SDF and its validated
compliant manifest. Change paths explicitly if your current passing plan differs.
Home comes from the chosen approach plan. No synthesis is run inside this launch.
The runtime SDF and plugin location are read from the verified manifest.

First run **preflight only** (no trajectory commands):

```bash
ros2 launch smm_gazebo_sim smm_massage_task_demo.launch.py \
  normal_force:=5.0 stroke_duration:=20.0 \
  out:=results/m10_rviz_preflight execute_task:=false
```

Expect both colored TCP ellipsoids in RViz and then the original M09
`PREFLIGHT_PASS`. Check the centers and axes visually, and the topic commands
below. The process stays open for inspection after a successful preflight.
Stop the entire launch (Ctrl+C), then use a **fresh output directory**:

```bash
ros2 launch smm_gazebo_sim smm_massage_task_demo.launch.py \
  normal_force:=5.0 stroke_duration:=10.0 \
  out:=results/m10_demo_5N_10s execute_task:=true
```

This automatically runs the same M09 task including its offline corridor
screening, live model/force/condition checks, approach, contact acquisition,
force hold, adaptive stroke, release, and return home. It leaves Gazebo/RViz
open after PASS. A nonzero task exit or a metric process exit shuts down
the launch; on an abort verify Gazebo stopped. No human-contact use.
The current M09 normal force limit remains 1–5 N.

The preflight gate waits for a progressing simulation clock, controller
Cartesian state, and both fresh, finite TCP ellipsoids in world, with centers
within 2 mm of the measured TCP while the robot is at home. No fixed wall
delay is used. It invokes M09 only after startup validation. M09 still
performs its own full safeguards; the gate is not a continuous safety monitor.

## Data flow

```text
/joint_states
   -> massage_metrics_relay (20 Hz cap, active_joint_names.yaml order)
      -> /massage/metrics/joint_states
         -> smm_metrics kinematic node -> raw kinematic ellipsoid
         -> smm_metrics dynamic node   -> raw dynamic ellipsoid
      -> raw axis / pose CSV logging + display-only scaled copies
         -> generic viz node (kinematic, orange)
         -> generic viz node (dynamic, blue)
         -> generated RViz config with SPHERE and principal-axis markers

M09 uses /joint_states and the original controller interfaces, unchanged.
```

The existing dynamic computation uses array order rather than joint names;
the relay prevents applying a permuted joint vector. Rate limiting reduces
metric computational load without affecting 1 kHz RIC or the M09 loop.

Both metric messages describe the **analytical TCP**, not the sphere center
or the point of contact. The dynamic map in the supplied C++ is Jop*M^-1,
computed without bias/gravity terms, not force manipulability. The launch uses
`body` / `com` (matching the supplied dynamic-node invocation example);
override `mass_matrix_representation` and `body_frame_selection` if needed.

Raw axes retain physical units. Visualization applies constant scales to the
separate display topics, by default kinematic 1.0, dynamic 0.1. These are just
visual scales, not a normalization or an assertion of comparable velocity and
acceleration magnitudes. Change `kinematic_display_scale` or
`dynamic_display_scale` on the next launch if needed; keep the same scales
when comparing anatomies. Both generic visualizer instances receive scaled
copies so their bodies and principal arrows use the same scale.

## Diagnostics

```bash
ros2 topic echo /massage/metrics/joint_states --once
ros2 topic hz /massage/metrics/joint_states
ros2 topic echo /smm/kinematic_manipulability_ellipsoid_trans_ndof --once
ros2 topic echo /smm/dynamic_manipulability_ellipsoid_trans_ndof --once
ros2 topic list | grep -E 'massage_|manipulability|/massage/metrics'
ros2 run tf2_ros tf2_echo world tcp
```

If RViz does not auto-subscribe, add Marker displays:
`/smm_viz/massage_kinematic_ellipsoid` and
`/smm_viz/massage_dynamic_ellipsoid`; MarkerArray displays:
`/smm_viz/massage_kinematic_axes` and `/smm_viz/massage_dynamic_axes`.
Fixed Frame = world. The generated RViz settings start from the existing
`smm_viz_tools/rviz/smm_gazebo_control.rviz`; pass an absolute
`rviz_config` to choose another starting config.

Output includes `m10_demo.rviz`, `m10_inputs.json` (input fingerprints,
scales, etc.), `m10_manipulability.csv` (raw semi-axes, their product and
condition, center, orientation and metric publication simulation timestamp),
and the original M09 outputs/plots. CSV metrics have publication timestamps,
not hardware-synchronized samples; exact synchronization to original joint
samples would require a change in the metric publishers. No directional or
sphere-center metrics are introduced by this integration.

## New SMM anatomy

Regenerate ALL robot-dependent synthesis files and the URDF, contact plan,
approach plan and compliant world/manifest for the new anatomy.
Use `data_dir`, `plan_dir`, `urdf`, `planning_sdf`, `runtime_manifest`
and `out` to select the new set. All relative plan/world/output paths are
resolved from `task_dir`. The launch checks the screened joint names/order
and YAML fingerprints that the contact plan recorded; M09 repeats its
normal live checks. No change to source code should be needed for another
feasible three-active-joint anatomy, but this assertion must be tested.

## Validation

Python syntax, named joint mapping, malformed input handling, RViz config
augmentation and launch construction tested offline using the previous
screened fixture and mocked launch actions. ROS 2, actual RViz rendering,
Gazebo runtime, C++ executable installation and timing require validation on
the target ROS 2 PC. No existing source files have been overwritten.
