# RAC — Robust adaptive Cartesian inverse dynamics

**Package:** `smm_gazebo_sim`  
**Controller plugin:** `smm_controllers/CartesianRobustAdaptiveInvDynController`  
**Controller instance:** `/smm_cartesian_controller`  
**Main launch:** `spawn_smm_gazebo_control_with_rviz.launch.py`  
**Benchmark:** `tasks/free_motion/cartesian_rectangle_benchmark.py`

This guide documents the n-active-DOF (currently 3,6 available, only tested for 3dof) Serial Metamorphic Manipulator (SMM)
free-motion experiment. The objective is to assess whether one controller
parameter set provides reliable Cartesian tracking across different synthesized
anatomies, without anatomy-specific gain retuning.

The task is a closed rectangular/square TCP trajectory in the world XY plane
at constant Z. The SMM stays in free space; no contact or external wrench is
commanded. The active joints execute Cartesian position references through the
existing inverse-dynamics controller. Kinematic and dynamic data change with
synthesis; controller gains are held fixed within a comparison campaign.

> Gazebo simulation only. This is a sampled benchmark, not continuous
> collision certification, an emergency stop, or validation for hardware or
> human-contact operation. On a runtime abort, stop/pause Gazebo: the active
> effort controller may keep its last target.

## 1. Prerequisites and package structure

The existing ROS 2 Kilted workspace must include `smm_synthesis`,
`smm_screws`, `smm_controllers`, `smm_gazebo_sim`, `smm_data`, `smm_metrics`
and `smm_viz_tools`. Use the current, tested versions of the free-motion
scripts (including the 50 mm minimum side length and simulation-clock/
telemetry synchronization fixes). Do not replace them with the older pilot
scripts that require a minimum side length of 100 mm.

The following files belong in the repository:

```text
smm_gazebo_sim/
├── launch/
│   ├── spawn_smm_gazebo_control.launch.py
│   ├── spawn_smm_gazebo_control_with_rviz.launch.py
│   └── smm_cartesian_benchmark.launch.py   # optional one-call wrapper
├── worlds/
│   ├── smm_empty_world.sdf
│   └── smm_empty_world_rtf075.sdf          # permanent benchmark world
└── tasks/
    ├── doc/
    │   └── rac/
    │       └── README.md
    └── free_motion/
        ├── cartesian_model.py
        ├── cartesian_rectangle_plan.py
        ├── cartesian_rectangle_benchmark.py
        └── results/                       # generated run directories
```

In each new terminal, source the workspace and define the working paths:

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
source install/setup.bash

ROOT="$HOME/ros2_ws/src/smm_class_pkgs"
SIM="$ROOT/smm_control/smm_gazebo_sim"
TASK="$SIM/tasks/free_motion"
DATA="$ROOT/smm_data/synthesis/yaml"
DEFAULTS="$ROOT/smm_control/smm_controllers/config/controller_defaults.yaml"
WORLD="$SIM/worlds/smm_empty_world_rtf075.sdf"
```

If your local controller repository is elsewhere, locate its source defaults
file with `find "$ROOT" -name controller_defaults.yaml -print`, then set
`DEFAULTS` to the correct source file. Do not edit the installed/generated
copy to change the source of truth.

Check the Python dependencies:

```bash
python3 -c 'import numpy, scipy, yaml, matplotlib, rclpy; print("Python dependencies OK")'
ros2 pkg executables smm_viz_tools | grep executed_tcp
```

The existing controller/plugin and ROS/Gazebo bridge must be available. If
source code, launch files, configuration or installed resources changed,
rebuild the affected packages using your existing colcon install mode and
source the overlay again. For example, for an existing symlink-install workspace:

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select smm_controllers smm_viz_tools smm_gazebo_sim
source install/setup.bash
```

If the workspace was not built with `--symlink-install`, keep its original
build mode. Rebuild `smm_synthesis` too if synthesis source configuration or
resources are installed by copy rather than symlink and have changed.

## 2. Install the permanent 75% real-time-factor world (once)

Earlier experiments ran with `/tmp/smm_empty_world_rtf075.sdf`. The tested world is located
in the package's `worlds/` directory, without modifying `smm_empty_world.sdf`
(other controller experiments may still use the original world).

If the previous temporary file still exists:

```bash
mkdir -p "$SIM/worlds" "$SIM/tasks/doc/rac"
if [ ! -e "$WORLD" ]; then
  cp /tmp/smm_empty_world_rtf075.sdf "$WORLD"
fi
sha256sum "$WORLD"
```

Verify the physics settings:

```bash
sed -n '/<physics[ >]/,/<\/physics>/p' "$WORLD"
```

```xml
<physics name="1ms" type="ignored">
  <max_step_size>0.001</max_step_size>
  <real_time_factor>0.75</real_time_factor>
</physics>
```

| Setting | Value |
| --- | --- |
| Physics time step | 1 ms |
| Target real-time factor (RTF) | 0.75 |
| Controller update rate | 1000 Hz (verify live) |
| Offline trajectory sampling | 100 Hz |
| Online reference command rate | Nominally 50 Hz in simulation time |
| Gravity | [0, 0, -9.81] m/s² |

RTF is a requested simulation speed, not a guarantee of actual performance.
It changes wall-clock pace, not the simulated trajectory duration. The 75%
setting helped reduce command-loop scheduling failures on the test PC.
Do not change the physics step or controller update rate between comparable
runs. Use **the same absolute permanent SDF path** for both the Gazebo launch
and benchmark `--world`; supplying a different file to the benchmark does not
change Gazebo's running world. Keep a single authoritative world, rather than
editing copied versions. If you also want to launch by installed relative
world name, ensure `worlds/` is installed by the package CMake rules and rebuild.
The absolute source path below avoids any ambiguity about stale installed SDFs.

## 3. Controller configuration

The existing controller defaults YAML contains the section
`cartesian_robust_adaptive_inv_dyn`. Edit the source section, retain its existing
YAML hierarchy and all unrelated settings, and pass the source file to the
launch explicitly using `controller_defaults_yaml:="$DEFAULTS"`.
Without that argument, the spawn launch ordinarily resolves the installed
`share/smm_controllers/config/controller_defaults.yaml` copy.

### Fixed versus adaptive robust control

The controller computes a nominal operational-space inverse-dynamics command
from Cartesian tracking errors. With `e = x_des - x` and
`e_dot = xdot_des - xdot`, the implemented formulation is summarized by

```math
a_{ref} = \alpha(K_p e + K_d \dot e)
```

```math
s = \dot e + \Lambda e,\qquad
W_{nom} = M_x a_{ref}+C_x+G_x
```

```math
W_{rob} = K_1 s + K_2\tanh(\kappa s),\qquad
W_{ad} = \hat\rho\odot\tanh(\kappa s)
```

```math
\tau = J_x^T(W_{nom}+W_{rob}+W_{ad})
```

The adaptive direction-wise uncertainty-bound estimate follows the configured
leakage/deadzone law, with projection onto bounded nonnegative values:

```math
\dot{\hat\rho}_i = \gamma_i\max(|s_i|-d,0)-\ell_i\hat\rho_i.
```

Here `alpha` is `task_acceleration_scale`, `d` is `adaptive_deadzone`, and
`gamma` and `ell` are adaptation rate and leakage, respectively. Effort and
velocity filtering are applied before issuing torque. The 3-DOF experiment is
translational; orientation gains remain zero. These equations summarize the
controller convention, not a proof of closed-loop stability; the detailed
mathematics and implementation analysis belong in the separate technical report.

With `adaptive_enabled: false`, the same plugin operates without its adaptive
wrench term; this is the fixed-robust baseline, not a validated adaptive test.

### Current RAC v2 starting configuration

Modify the following keys inside the existing controller section. This is the
recommended common profile from the latest tuning sequence; save and verify
its live parameter dump for every run. Do not replace other controller sections.

```yaml
kp_position: [300.0, 300.0, 300.0]
kd_position: [40.0, 40.0, 40.0]
kp_orientation: [0.0, 0.0, 0.0]
kd_orientation: [0.0, 0.0, 0.0]

lambda_position: [15.0, 15.0, 15.0]
lambda_orientation: [0.0, 0.0, 0.0]

k1_position: [5.0, 5.0, 5.0]
k2_position: [5.0, 5.0, 5.0]
k1_orientation: [0.0, 0.0, 0.0]
k2_orientation: [0.0, 0.0, 0.0]
tanh_kappa: 1.0
task_acceleration_scale: 0.5

adaptive_enabled: true
adaptive_gain_position: [50.0, 50.0, 80.0]
adaptive_gain_orientation: [0.0, 0.0, 0.0]
adaptive_leakage_position: [1.5, 1.5, 1.5]
adaptive_leakage_orientation: [1.5, 1.5, 1.5]
adaptive_rho_initial_position: [0.0, 0.0, 0.0]
adaptive_rho_initial_orientation: [0.0, 0.0, 0.0]
adaptive_rho_min_position: [0.0, 0.0, 0.0]
adaptive_rho_min_orientation: [0.0, 0.0, 0.0]
adaptive_rho_max_position: [50.0, 50.0, 50.0]
adaptive_rho_max_orientation: [0.0, 0.0, 0.0]
adaptive_deadzone: 0.0015
```

Retain the existing operational dynamics and effort/velocity safeguards:
`operational_dynamics_method: exact_with_damped_fallback`,
`operational_damping: 0.05`, `gravity_representation: body`,
`orientation_condition_scaling: true`, `condition_soft_limit: 500.0`,
`condition_hard_limit: 2000.0`, `enforce_velocity_limits: true`,
`hold_initial_position: true`, `fixed_frame: world`, and full debug state
publishing. Leave `x_des`, `xdot_des` and `orientation_des` empty for the
initial hold policy. The generated controller data directories must match the
current synthesis data. The measured live effort limits in the 3-DOF tests
were [80, 55, 55] Nm and joint velocity limits [4.0841, 4.0841, 4.0841] rad/s;
the executor enforces stricter sampled caps (see Section 8).

The original verified Anatomy C used a different, fixed-robust profile:
`kp_position: [200, 200, 200]`, `kd_position: [30, 30, 30]`, and
`adaptive_enabled: false`, otherwise the same documented nominal robust
settings. The larger original `k1=k2=50`, `tanh_kappa=25` profile caused
oscillations in earlier trials; it is not the recommended configuration.

**Important:** `--adaptive on/off` is an expectation checked by the benchmark.
It does not set the controller parameter. Change `adaptive_enabled` in the
source defaults, then respawn and verify. Do not assume that changing a YAML
file or parameter server value after activation updates internal control gains.

## 4. Change the anatomy and launch the simulation

1. Stop the previous Gazebo/RViz, benchmark and any interactive synthesis GUI
   publishing joint states.
2. Change the anatomy only in the **source parameters of `smm_synthesis`**.
   Vary pseudojoint count and/or angles while retaining the current 3 active
   revolute joints and corresponding 3-DOF Xacro. Do not manually edit any
   generated file in `smm_data/synthesis/yaml`.
3. Choose an initial joint configuration verified for the new model. A home
   that works for one anatomy may be poorly conditioned for another. Use the
   selected screened anchor from Section 7 if available.
4. Spawn the robot and run synthesis automatically.

In Terminal 1 (after defining the paths in Section 1):

```bash
# Example initial q, verified for the original Anatomy C baseline.
# Replace with the screened home for the actual new anatomy.
HOME_Q='[0.0,0.0,-0.6]'

ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py \
  controller_type:=cartesian_robust_adaptive_inv_dyn \
  controller_defaults_yaml:="$DEFAULTS" \
  run_synthesis:=true \
  data_dir:="$DATA" \
  xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
  world:="$WORLD" \
  initial_joint_positions:="$HOME_Q" \
  activate_controller:=true \
  start_k3d40_force_pipeline:=false \
  start_rqt_plot:=false
```

`run_synthesis:=true` regenerates the anatomy-dependent model and control
configuration. Only set `run_synthesis:=false` when the existing generated
files are known to belong to the desired anatomy. The task is free motion,
so the massage force pipeline and contact environment are not necessary.

The current 3-DOF active-joint order is:

1. `base_plate__base_link`
2. `active_module_a_1__active_module_b_1`
3. `active_module_a_2__active_module_b_2`

Confirm the order for the actual controller (do not assume `/joint_states`
uses this same message-array order; the benchmark reorders by joint name).
`initial_joint_positions` changes the simulation start, not pseudojoint
structure. Near-zero active angles are not intrinsically invalid; choose home
based on the model, clearance, conditioning and tracking performance.

List supported launch arguments when needed:

```bash
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py --show-args
```

### Verify the live controller before execution

In Terminal 2, source the workspace as in Section 1 and run:

```bash
ros2 control list_controllers
ros2 param get /controller_manager update_rate
ros2 param get /smm_cartesian_controller joints

for p in adaptive_enabled kp_position kd_position lambda_position k1_position k2_position tanh_kappa task_acceleration_scale; do
  ros2 param get /smm_cartesian_controller "$p"
done

ros2 topic echo /joint_states --once
ros2 topic echo /smm_cartesian_controller/jacobian_condition --once
```

Expected active plugin:

```text
smm_cartesian_controller  smm_controllers/CartesianRobustAdaptiveInvDynController  active
```

Also verify visually that the robot holds the initial configuration without
oscillation and that no stale command publisher remains active. A single
joint-state sample alone does not establish a stable hold; the executor
performs a stationary validation window before planning and execution.

## 5. Preflight and execute the rectangle

### Recommended starting benchmark: 50 × 50 mm, 20 s per side

Use Terminal 2; re-establish the variables from Section 1 if it is new.
`ANATOMY` is an experiment label, not a selector for synthesis parameters.
For example, `D2` identifies a new successfully reported anatomy after an
unfavorable D trial. Use a new label for a materially different synthesis.

```bash
cd "$TASK"
ANATOMY=D2
ADAPTIVE=on

ARGS=(
  --anatomy "$ANATOMY"
  --adaptive "$ADAPTIVE"
  --world "$WORLD"
  --side 0.05
  --side-duration 20.0
  --transit-duration 20.0
  --placement auto
  --direction auto
  --search-seeds 124
  --seed-step 0.3
)

# Live preflight only: no task targets published.
python3 cartesian_rectangle_benchmark.py "${ARGS[@]}"
```

Wait for `RAC LIVE STATE PASS`, `SCREEN PASS`, telemetry synchronization and
`PREFLIGHT_PASS: No commands published`.

Then, with the simulation still at its stable initial pose:

```bash
python3 cartesian_rectangle_benchmark.py "${ARGS[@]}" --execute --plot
```

The execution performs a new live preflight and plans again from the measured
home. It does not blindly execute the previous CSV. Each invocation gets its
own UTC-stamped result directory. Successful completion is reported as
`PASS: Complete screened rectangle, returned to home and settled`.

The square itself lasts 80 simulation seconds. If the task is displaced from
home, the executor may additionally perform approach and return transits of
20 s each, increasing nominal motion time to 120 simulation seconds. The
final settling check adds further time. With RTF 0.75, wall time will be
longer than simulation time.

### Reference geometry

For a fixed starting TCP `p0 = [x0, y0, z0]`, the four edges have directions
`[sx*side, 0, 0]`, `[0, sy*side_y, 0]`, and their negatives. Both initial and
final points coincide. Each side uses a smooth quintic time scaling
`h(u) = 10*u^3 - 15*u^4 + 6*u^5`, `u` in [0, 1].

The geometry is Cartesian on the four edges; optional transfer to/from the
anchor uses a screened joint-space quintic, converted to TCP pose references
by FK. No independently specified orientation trajectory or desired velocity
channel is added by the benchmark: it publishes `geometry_msgs/msg/PoseStamped`
on the existing controller desired-pose topic. Do not assume commanded
velocity feedforward exists just because the trajectory is time-parameterized.

## 6. Task-placement and timing arguments

| Python argument | Meaning | Supported values / default |
| --- | --- | --- |
| `--anatomy` | Experiment/output label | A by default; letters, digits, `_`, `-` |
| `--adaptive` | Expected live adaptation state | `on` / `off`; default `on` |
| `--side` | X edge length, m | 0.05–0.20; default 0.10 |
| `--side-y` | Y edge length, m | 0.05–0.20; defaults to X length |
| `--side-duration` | Time per edge, simulation s | 5–30; default 15 |
| `--transit-duration` | Time per approach or return, simulation s | 10–60; default 20 |
| `--direction` | Signs of the first X and Y edges | `auto`, `pp`, `pn`, `np`, `nn` |
| `--placement` | Anchor search strategy | `auto` (default), `home` |
| `--start-xyz` | Fixed world-coordinate corner in m | Three floats, overrides translation search |
| `--search-seeds` | Maximum additional grid seed candidates | 1–124; default 28 |
| `--seed-step` | Joint-grid spacing, rad | 0.1–0.6; default 0.3 |
| `--world` | Actual world file used by Gazebo | Explicit permanent SDF recommended |
| `--startup-timeout` | Startup/feedback wait budget, wall s | Positive; default 240 |
| `--out` | Explicit fresh output directory | Optional; must not exist already |
| `--execute` | Enable simulated task motion | Default: preflight only |
| `--plot` | Generate result plots after execution | Optional |
| `--offline-urdf` | Expanded URDF for no-ROS geometry screening | Mutually exclusive with `--execute` |
| `--home-q` | Initial joints for offline screening only | Three radian values; default [0, 0, -0.6] |

The direction labels indicate sign pairs: `pp` means +X/+Y; `pn` +X/-Y;
`np` -X/+Y; `nn` -X/-Y. The `auto` mode first tests the current TCP corner,
then can test other candidate corners obtained from FK of nearby feasible
joint seeds. It searches a bounded grid and returns the first passing
sampled candidate, not the globally optimal or minimum-condition path.
The number of feasible grid seeds may be smaller than the requested budget.

To compare exactly the same world rectangle, supply the same start, direction,
sides and durations to each anatomy, and verify feasibility independently.
Automatic placement establishes morphology-specific rectangles of equal size,
not necessarily identical physical locations or dexterity demands.

## 7. Select a better home if the approach fails

A successful offline plan is a **geometric and kinematic feasibility check**;
it does not predict closed-loop dynamic tracking error. When Anatomy D's
rectangle was screened successfully from the default home but its approach
aborted, we reused the chosen anchor as a new initial configuration instead
of unnecessarily relaxing the tracking guards.

Recover a candidate from the latest run's `rectangle_plan.json` (find the
directory using Section 10, or set `RUN` to a specific prior run):

```bash
# Set RUN to an existing run with a successful rectangle_plan.json.
python3 - "$RUN/rectangle_plan.json" <<'PY'
import json
import sys
p = json.load(open(sys.argv[1]))
assert p["result"] == "PASS", "No passing plan to reuse"
print("Original home [rad]:", p["home_q_rad"])
print("Selected anchor [rad]:", p["anchor_q_rad"])
print("World corner [m]:", p["anchor_m"])
print("Direction:", p["direction"])
print("Maximum planned condition:", p["max_condition"])
print("Launch argument:")
print("initial_joint_positions:='" + json.dumps(p["anchor_q_rad"]) + "'")
PY
```

Restart Gazebo using this new initial joint vector, **only for the same
synthesized model**, and verify the actual joint positions. Re-run preflight
and execute from the new home. Use `--placement home` to restrict the task
corner to the new measured home, or `--direction pn` (for example) to preserve
an earlier passing direction. Use `--start-xyz` to deliberately reproduce the
exact prior world corner when required. For a required approach that is
kinematically safe but dynamically difficult, a fresh trial with a longer
`--transit-duration` (e.g. 40 s) can investigate tracking lag without changing
the gains or guard thresholds.

The original D example's screened home was approximately
`[-0.3, 0.6, -1.2]` rad. It removed the initial approach but the later square
still failed; those values are **not** a universal home or a completed D PASS.

You may also screen a saved expanded URDF without ROS:

```bash
python3 cartesian_rectangle_benchmark.py \
  --anatomy D_offline \
  --offline-urdf "$RUN/live_robot.urdf" \
  --adaptive on
  --home-q -0.3 0.6 -1.2 \
  --world "$WORLD" \
  --side 0.05 --side-duration 20.0 \
  --direction auto --placement auto \
  --search-seeds 124 --seed-step 0.3 \
  --execute --plot
```

Use a URDF belonging to the intended synthesized anatomy. The no-ROS mode
reports `OFFLINE_PASS` or `OFFLINE_FAIL`; it cannot validate an active
controller or the newly generated dynamics. `--home-q` does not spawn or move
Gazebo. A fully automated *offline search before spawning* for a new synthesis
is a potential future integration; the current verified workflow still starts
the live robot before automatic placement, with optional offline URDF screening.

## 8. Planning, live validation and safeguards

The planner uses the generated robot geometry, samples continuation IK and
checks world/self clearances, joint margins, reference joint speeds, Jacobian
condition and determinant branch continuity. The live executor additionally
checks the active plugin, parameter state, simulation time, live URDF, joint
names, model data fingerprints, fresh and synchronized feedback, stationary
home, and reference publisher ownership. It checks interpolated commands and
measured states during execution.

| Guard | Current benchmark |
| --- | --- |
| Offline reference sample frequency | 100 Hz |
| IK position residual (planner tolerance) | 1e-6 m |
| Joint-limit margin | 0.05 rad |
| Maximum Jacobian condition number | 100 |
| Reference joint speed cap | 0.25 rad/s, limited further by model |
| Measured joint speed cap | 0.30 rad/s, limited further by live/model limits |
| World clearance (offline/online) | 5 mm / 3 mm |
| Self-clearance (offline/online) | 1 mm / 1 mm |
| TCP tracking error | 5 mm |
| Joint trajectory tracking error | 0.05 rad |
| Effort guards | Live/model effort-limit minimum per joint |

The benchmark Jacobian limit is separate from the controller's internal
orientation condition scaling thresholds. An abort with Cartesian error below
5 mm may still be correct if the joint tracking error exceeds 0.05 rad. Guard
values are sampled simulation controls; they do not prove all inter-sample
states are collision-free. The pose trajectory is planned offline, but control
and tracking/guard evaluation use actual live measurements. The task is not
open-loop joint CSV playback.

During script development, the command loop's simulation timing and freshness
checks required synchronization improvements after blocking offline planning.
Retain those changes and the actual tested code. Nominal 50 Hz reference
publication is not a hard real-time guarantee on a Python executor. A timing
failure must be diagnosed separately from dynamics/geometry (see Section 11).

## 9. RViz visualization and live diagnostics

The existing Gazebo/RViz spawn launch supports the desired TCP and Jacobian
condition markers and optional manipulability ellipsoids. Use the current
`smm_viz_tools/smm_ellipsoid_ndof_viz_node` for generic ellipsoid conversion;
use the metric computation nodes in `smm_metrics`, not the deprecated
specialized visualizers, when adding separate kinematic/dynamic displays.

### Executed TCP path

The new `smm_executed_tcp_path_marker_node` subscribes to measured Cartesian
TCP state (`PoseStamped`), samples valid world-frame positions, and publishes
`MarkerArray` on `/smm_viz/executed_tcp_path`. It is independent of the task
and works with any Cartesian controller publishing this compatible state.
It displays measured path history, not the planned or desired path. The
marker is rate/distance filtered, not an exhaustive measurement log.

If it is not already started by your launch, run in a separate sourced terminal:

```bash
ros2 run smm_viz_tools smm_executed_tcp_path_marker_node --ros-args \
  -p use_sim_time:=true \
  -p input_topic:=/smm_cartesian_controller/current_cartesian_state \
  -p marker_topic:=/smm_viz/executed_tcp_path \
  -p frame_id:=world
```

In RViz, set Fixed Frame to `world`, add a `MarkerArray` display and select
`/smm_viz/executed_tcp_path`. Save the RViz configuration in your existing
`smm_viz_tools/rviz/` directory if you wish to retain this display.
Clear the measured path before each new execution:

```bash
ros2 service call /smm_executed_tcp_path_marker_node/clear std_srvs/srv/Trigger '{}'
```

To start it in the existing `spawn_smm_gazebo_control_with_rviz.launch.py`,
add the following `Node` to the returned launch actions if it has not already
been integrated, then rebuild/re-source the package. Do not start a second
instance on the same topics when the launch already provides one.

```python
executed_tcp_path = Node(
    package='smm_viz_tools',
    executable='smm_executed_tcp_path_marker_node',
    name='smm_executed_tcp_path_marker_node',
    output='screen',
    parameters=[{
        'use_sim_time': True,
        'input_topic': '/smm_cartesian_controller/current_cartesian_state',
        'marker_topic': '/smm_viz/executed_tcp_path',
        'frame_id': 'world',
    }],
)
```

(`Node` comes from `launch_ros.actions`. Add the variable to the launch
`LaunchDescription` list; defining it alone does not start it.) The existing
node defaults use a 50 Hz source sampling limit, a 0.2 mm distance threshold,
10 Hz wall-time marker publication, and a bounded history of 20,000 points.
The trace may include approach and return. The CSV is the authoritative data
for quantitative tracking analysis.

### Essential controller diagnostics

```bash
ros2 topic list | grep smm_cartesian_controller
ros2 topic info /smm_cartesian_controller/desired_cartesian_state -v
ros2 topic echo /smm_cartesian_controller/commanded_torque --once
ros2 topic echo /smm_cartesian_controller/jacobian_condition --once
ros2 topic echo /smm_cartesian_controller/jacobian_singular_values --once
ros2 topic echo /smm_cartesian_controller/sliding_variable --once
ros2 topic echo /smm_cartesian_controller/adaptive_rho --once
ros2 topic echo /smm_cartesian_controller/adaptive_wrench --once
```

With adaptation disabled, the adaptive wrench should be inactive and the
reported rho was zero in the C baseline. When enabled, verify the adaptive
response against the sliding error; enabled adaptation does not guarantee
large or even nonzero values at a perfectly tracked pose or below deadzone.
Monitor nominal and robust wrench topics as required. Avoid unnecessary
high-rate topic echo or plotting during an execution if it affects scheduling.

## 10. Results and reproducibility

Every invocation creates a distinct timestamped directory (UTC):

```text
tasks/free_motion/results/anatomy_D2/
└── RAC_<UTC timestamp>/
    ├── live_robot.urdf
    ├── synthesis_snapshot/
    ├── world.sdf
    ├── rectangle_plan.json
    ├── rectangle_plan.csv
    ├── rectangle_summary.json
    ├── rectangle_tracking.csv
    ├── rectangle_diagnostics.jsonl
    ├── rectangle_tracking.png
    └── rectangle_xy.png
```

Files appear depending on the stage reached; preflight or failed runs can lack
execution logs and plots. The image extension may differ if a plot was later
converted for sharing. The summary contains result/reason, actual controller
parameters, URDF/world/synthesis/script hashes, guard settings and final
tracking statistics when execution passes. The plan JSON stores the selected
corner, `anchor_q_rad`, direction, the actual rectangle corners, minimum
clearance and joint margin, maximum condition and reference velocities. The
tracking CSV stores live TCP/joint tracking, command effort, controller and
independent FK condition, adaptive gain and adaptive wrench. The diagnostics
JSONL retains discovered diagnostic messages (and compatible optional
manipulability topics if they are available when the benchmark starts).
These are sampled measurements, not a lossless rosbag of every update.

Locate the latest run for an anatomy (not necessarily successful):

```bash
cd "$TASK"
ANATOMY=D2
RUN=$(python3 - "$ANATOMY" <<'PY'
from pathlib import Path
import sys
runs = list(Path('results', 'anatomy_' + sys.argv[1]).glob('RAC_*'))
if not runs:
    raise SystemExit('No matching result directories')
print(max(runs, key=lambda p: p.name).resolve())
PY
)
if [ -n "$RUN" ]; then
  echo "$RUN"
  ls -lh "$RUN"
  python3 -m json.tool "$RUN/rectangle_summary.json"
  xdg-open "$RUN"
fi
```

Extract the important values without printing the entire report:

```bash
python3 - "$RUN/rectangle_summary.json" <<'PY'
import json
import sys
s = json.load(open(sys.argv[1]))
p = s.get('controller_parameters', {})
g = s.get('offline_plan', {})
print('Result:', s.get('result'), s.get('reason'))
print('Initial q [rad]:', s.get('initial_q_rad'))
print('Adaptive:', p.get('adaptive_enabled'))
print('Kp / Kd:', p.get('kp_position'), p.get('kd_position'))
print('Corners [m]:', g.get('corners_m'))
print('Sides [m]:', g.get('sides_m'))
print('Direction:', g.get('direction'))
print('Tracking metrics:', s.get('stroke_metrics'))
print('Peak commanded torque [Nm]:', s.get('max_abs_torque_Nm'))
print('Peak condition:', s.get('peak_condition'))
print('URDF SHA256:', s.get('urdf_sha256'))
print('World SHA256:', s.get('world_sha256'))
PY
```

Preserve the exact source synthesis settings for each anatomy, the controller
YAML and actual reports, and record Git revisions of the SMM packages. The
script records hashes and snapshots, but they do not substitute for complete
source-version provenance. Keep large runtime outputs local or in a dedicated
experiment archive; commit the working code, permanent SDF and documentation,
not Python caches or every generated run. Do not manually edit generated
`smm_data` to recreate a previous anatomy: restore its source synthesis inputs
and regenerate.

## 11. Troubleshooting

| Output | Interpretation and action |
| --- | --- |
| `Invalid dimensions/duration` | Check all argument ranges in Section 6. For example, `--search-seeds 150` is invalid; maximum is 124. |
| `unrecognized arguments: -- execute --plot` | Remove the space after `--`: use `--execute --plot`. |
| `Adaptive mode mismatch` | Change the source defaults and respawn; verify the live `adaptive_enabled` value. |
| Controller uses unexpected gains | Pass `controller_defaults_yaml` explicitly, verify the parameter dump and investigate source/installed/generated YAML selection. Never hand-edit generated files. |
| Robot oscillates or joint velocity guard fails before planning | Stop simulation and inspect the active controller/gains and joint/torque state. Do not execute or simply relax the guards. |
| `IK residual` / `Jacobian guard/branch` | A sampled reference fails geometry/conditioning; try a different corner, direction or screened home. Broaden placement search within its supported limits. |
| All candidate paths fail | The bounded search did not find a feasible task. This is not a proof that all XY motion is infeasible. Change task placement or anatomy rather than run an unscreened path. |
| `SCREEN PASS` followed by approach tracking abort | Geometric feasibility is not dynamic feasibility. Use the screened anchor as a new home, or examine slower approach timing. |
| `Tracking guard` during the square | Check both TCP and joint tracking limits, controller gains, condition and effort. Keep failed runs and record the reason. |
| `Stale p timestamp` / synchronization timeout | Confirm single simulation clock and correct source data, and retain the telemetry resynchronization fixes. Restart if needed. |
| `Simulation command loop missed timing budget` | Verify the actual world uses RTF 0.75, keep 1 ms physics, close excessive debug/plot consumers and investigate host scheduling or ROS feedback. Do not treat this as proof of controller instability. |
| Unexpected desired-pose publishers | Stop competing GUI/task command publishers. The benchmark requires exclusive ownership beyond the controller's own publication. |
| Runtime `ABORT` | Stop/pause Gazebo; no new references are sent but the effort controller can hold the last target. Restart from a verified initial state before retesting. |

## 12. Optional one-call benchmark launch

If `smm_cartesian_benchmark.launch.py` from the earlier free-motion pilot is
present and installed, it includes the same spawn/RViz launch and starts the
benchmark with its startup gate. The manual two-terminal sequence above is the
verified test route; this wrapper is an optional convenience and should be
smoke-tested with the current local synchronization and visualization changes.

```bash
ros2 launch smm_gazebo_sim smm_cartesian_benchmark.launch.py \
  anatomy:=D2 run_synthesis:=true \
  controller_defaults_yaml:="$DEFAULTS" \
  world:="$WORLD" home_q:="$HOME_Q" \
  side:=0.05 side_duration:=20.0 transit_duration:=20.0 \
  placement:=auto direction:=auto search_seeds:=124 seed_step:=0.3 \
  adaptive:=on execute_task:=false plot:=true
```

After a preflight-only pass, stop this launch and restart with
`execute_task:=true` when ready to run. The existing wrapper is designed to
shut down on executor failure and leave the visualizers open on success.
`home_q` here is a **launch argument forwarded to initial joint positions**,
unlike the standalone Python `--home-q` option (offline only).

## 13. Experimental status and comparison protocol

| Anatomy | Task | Controller configuration | Result |
| --- | --- | --- | --- |
| C | 50 × 50 mm square, 20 s/side, direction `np` | Kp=200, Kd=30, adaptive OFF | PASS — archived summary and CSV verified |
| D (original candidate) | 50 × 50 mm square, direction `pn` | Fixed-robust trials; later adaptive tuning attempted | Approach and subsequent square tracking failures reported; not a completed PASS |
| D2 (new synthesis) | 50 × 50 mm square, 20 s/side, automatic placement | RAC v2 adaptive ON requested | PASS reported by operator; exact live gains, pose and tracking statistics to be confirmed from saved run |

Measured results for the archived C baseline:

| Metric | Value |
| --- | ---: |
| RMS TCP tracking error (rectangle edges) | 1.039 mm |
| Mean TCP tracking error | 0.886 mm |
| Maximum TCP tracking error | 1.779 mm |
| 95th percentile error | 1.707 mm |
| Final logged positioning error | 0.018 mm |
| Maximum measured Jacobian condition number | 9.731 |
| Maximum absolute commanded joint effort | [0.029, 0.955, 0.303] Nm |
| Peak joint tracking error over logged run | 0.02386 rad |

C and D2 demonstrate the working procedure, but they do **not** yet establish
that a single gain profile or adaptation alone produces improved performance
across anatomies. C had different nominal gains and adaptation disabled. D2's
exact numeric metrics were not available when this README was prepared.
Do not report an unmeasured result for Anatomy E or generalize these two
successes into a claim of anatomy-independent closed-loop stability.

For the PhD campaign:

1. Freeze one common parameter set (start with RAC v2) and the permanent world.
2. Select distinct synthesized anatomies, retaining their source parameters.
3. Screen and record each home/corner/direction. Use an identical world path
   when simultaneously feasible, otherwise report morphology-specific placement.
4. Repeat the same task per anatomy with adaptation OFF and ON, respawning
   with the same model, home, other gains, path, timing and environment.
5. Compare RMS/peak/p95 TCP error, joint tracking and torque effort, condition,
   adaptive gain/wrench, completion rate and abort reasons. Use repeated trials
   and report offline feasibility failures separately from runtime failures.
6. Record task speed and distinguish simulated time from elapsed wall time.

The detailed mathematical development, stability considerations and scientific
comparison will be documented in the separate RAC LaTeX technical report.
