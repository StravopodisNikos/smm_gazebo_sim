# RIDOSC — Free-motion execution tutorial for SMMs

**Controller:** Robust Inverse Dynamics Operational Space Control (RIDOSC)  
**Repository:** SMM ROS 2 control framework  
**Environment:** ROS 2 Kilted, Gazebo Sim, Ubuntu  
**Validation checkpoint:** 31 December 2026  
**Tested in Gazebo:** 3-DOF, Anatomy F, nominal model, 50 × 50 mm rectangle — **PASS**

This is a standalone operating guide for the corrected RIDOSC controller. It covers
synthesis, configuration, launch, screening, execution, result inspection and
reuse on other SMM anatomies. No RIDOSC* comparison is required.

> The controller and the shared model adapters are designed for runtime N-DOF
> operation (3–6 active joints). The existing free-motion rectangle planner and
> benchmark are presently **3-DOF translational**. Do not execute this benchmark
> on a 4-, 5- or 6-DOF SMM until the task infrastructure is upgraded and the
> corresponding selected task has been validated.

---

## 1. Validated experiment

| Setting | Value |
|---|---|
| Anatomy | F |
| Number of active joints | 3 |
| Controller selection | `cartesian_robust_inv_dyn` |
| ROS controller plugin | `smm_controllers/CartesianRobustInvDynController` |
| Runtime controller | `/smm_cartesian_controller` |
| Active joint home, synthesis order | `[0.1, 0.1, -0.1]` rad |
| Task | World XY rectangle; free space, no contact |
| Side lengths | 0.05 m × 0.05 m |
| Time per side | 30 s, simulation time |
| Direction | `np` (negative X, positive Y) |
| Reference | `trajectory` (pose, desired velocity and acceleration) |
| Nominal stroke duration | 120 simulation seconds |
| Planner search | 124 candidate seed limit, 0.3 rad grid spacing |
| Plant | Nominal SMM; no uncertainty case or injected disturbance |
| Planner samples | 12,001 |
| Maximum planned Jacobian condition number | 24.667 |
| Result | **PASS — complete screened rectangle, returned to home and settled** |

The successful operator log recorded a largest displayed TCP error of 2.372 mm
and a displayed error of 0.122 mm at the beginning of final hold. These are
**console samples**, not the exact full-run maximum or settled-state error.
For those quantities, inspect the saved CSV and summary JSON.

Recorded live starting configuration:

```text
[0.10002211107342884, 0.1000749580591134, -0.10004906666841967]
```

Screened TCP start in world coordinates, approximately:

```text
[0.04390, -0.37064, 0.61311] m
```

Original successful result directory (preserve it):

```text
~/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/tasks/free_motion/
  results/anatomy_F/RIDOSC_validation_20261231T173506Z/
```

The operator also saved the live controller parameter dump in that run.

## 2. Controller overview

RIDOSC combines nominal operational-space inverse dynamics and fixed robust
feedback. It does not have adaptive gains or an online parameter regressor.

Using desired-minus-measured selected task error $e$ and task velocity error
$e_v$, the implemented control structure is

```math
a_r = a_d + \alpha(K_p e + K_d e_v),
\qquad s = e_v + \Lambda e,
```

```math
F_{nom} = M_x a_r + C_x + G_x,
\qquad F_{rob} = K_1 s + K_2\tanh(\kappa s),
```

```math
\tau_{raw}=J_x^T(F_{nom}+F_{rob}).
```

The controller then applies its existing joint-velocity effort filter and joint
effort limits to obtain the final command. Near poor conditioning the optional
orientation scaling applies to the angular acceleration reference, not to the
entire robust wrench. The 3-DOF experiment uses translational task components.

All joint quantities and selected-task quantities use the active DOF N. The full
hybrid Jacobian has 6 × N dimensions, ordered [linear XYZ; angular XYZ]. In the
current nonredundant formulation Jx uses the first N rows. The controller's
corrected source checks interface ordering, dimensions, finite values and
kinematics/dynamics Jacobian agreement before writing effort.

## 3. Workspace and prerequisites

The commands below assume this workspace layout:

```text
~/ros2_ws/
├── src/smm_class_pkgs/
│   ├── smm_synthesis/
│   │   ├── config/yaml/3dof/
│   │   └── urdf/3dof/
│   ├── smm_screws/
│   ├── smm_data/synthesis/yaml/
│   └── smm_control/
│       ├── smm_controllers/
│       │   ├── config/controller_defaults.yaml
│       │   └── src/cartesian_space/cartesian_robust_id_controller.cpp
│       └── smm_gazebo_sim/
│           ├── launch/
│           ├── worlds/
│           └── tasks/free_motion/
│               ├── cartesian_rectangle_benchmark.py
│               ├── cartesian_rectangle_plan.py
│               ├── cartesian_trajectory_reference.py
│               ├── cartesian_model.py
│               ├── smm_uncertainty.py
│               └── results/
└── install/
```

Install/retain the corrected RIDOSC revision that passed the experiment. The
previous update archive contains the installer, source revision and optional
N-DOF configuration checker. Do not reinstall or overwrite your source if your
working controller already passes.

For restoring the corrected revision in a fresh compatible checkout only:

```bash
cd "$HOME/Downloads"
tar -xzf smm_ridosc_validation_update.tar.gz
UP="$HOME/Downloads/smm_ridosc_validation_update"
CTRL="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_controllers"
python3 "$UP/install.py" --controllers "$CTRL" --check
# Proceed only if the checker confirms compatibility or reports already installed.
python3 "$UP/install.py" --controllers "$CTRL" --apply
```

The installer checks the expected source revision and makes a backup when
applying changes. If the check refuses the source, stop and inspect the
current revision; do not force a replacement. Rebuild as in Section 4.2.
The archive does not replace the live benchmark, the launch or shared model
adapters. Retain the compatible experimental infrastructure already installed.

### 3.1 Environment variables — run in every new terminal

Copy this entire block into both Terminal A (Gazebo) and Terminal B (benchmark).
Bash variables defined in one terminal are not automatically available in another.

```bash
source /opt/ros/kilted/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

export WS="$HOME/ros2_ws"
export ROOT="$WS/src/smm_class_pkgs"
export CTRL="$ROOT/smm_control/smm_controllers"
export SIM="$ROOT/smm_control/smm_gazebo_sim"
export SYN="$ROOT/smm_synthesis"
export DATA="$ROOT/smm_data/synthesis/yaml"
export TASK="$SIM/tasks/free_motion"

export UP="$HOME/Downloads/smm_ridosc_validation_update"
export DEFAULTS="$HOME/Downloads/ridosc_rac_off_matched.yaml"
export WORLD="$SIM/worlds/smm_empty_world_rtf075.sdf"

export ANATOMY="F"
export DOF=3
export XACRO="urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro"
export HOME_Q="[0.1,0.1,-0.1]"
```

The defaults filename is historical; that file contains the RIDOSC
reference profile prepared for this validation and can be used without running RIDOSC*. The actual SDF used by Gazebo and
the benchmark must be identical. If your working SDF is stored elsewhere,
replace WORLD with its actual absolute path in **both terminals**.

Check the environment and files before launching:

```bash
echo "$ROS_DISTRO"
ros2 pkg prefix smm_controllers
ros2 pkg prefix smm_gazebo_sim
ros2 pkg prefix smm_synthesis

python3 -c 'import numpy, scipy, yaml, matplotlib, rclpy; print("Dependencies OK")'

ls -l "$WORLD" "$DEFAULTS"
ls -l "$TASK/cartesian_rectangle_benchmark.py"
ls -l "$(ros2 pkg prefix --share smm_synthesis)/$XACRO"
```

If the world path fails, locate the correct one before doing anything else:

```bash
find "$SIM" "$(ros2 pkg prefix --share smm_gazebo_sim)" -name '*.sdf'
```

Use the same SDF as the previous validated run when reproducing its conditions.
Do not silently substitute a different world or physics configuration.

## 4. Select and synthesize the SMM

### 4.1 Choose the actual structure/anatomy

The existing 3-DOF Xacro loads structure and connectivity input from the
`smm_synthesis` package. In the reviewed Xacro, these are:

```text
config/yaml/3dof/assembly_3dof.yaml
config/yaml/3dof/connectivity_3dof.yaml
```

Confirm the definitions in the Xacro currently installed in your workspace:

```bash
SYN_SHARE="$(ros2 pkg prefix --share smm_synthesis)"
grep -nE 'name="(assembly_yaml|connectivity_yaml)"' "$SYN_SHARE/$XACRO"

ls -l "$SYN/config/yaml/3dof/assembly_3dof.yaml"
ls -l "$SYN/config/yaml/3dof/connectivity_3dof.yaml"

diff -u "$SYN/config/yaml/3dof/assembly_3dof.yaml" \
        "$SYN_SHARE/config/yaml/3dof/assembly_3dof.yaml"

diff -u "$SYN/config/yaml/3dof/connectivity_3dof.yaml" \
        "$SYN_SHARE/config/yaml/3dof/connectivity_3dof.yaml"
```

For Anatomy F, make sure the assembly contains the exact structure string,
pseudo-joint positions and assembly parameters used in the successful trial.
The original values are not invented here: use your saved synthesis design or
recover them from your authoritative anatomy inputs. The previous run's
`synthesis_snapshot/` is useful for verification of the generated model; it is
not necessarily a drop-in replacement for the source assembly template.

For another anatomy, stop existing simulations, select the desired saved inputs
in the synthesis package and inspect the Xacro again. Back up or version the
current YAML files before replacing them. Do not edit the generated
`active_joint_names.yaml`, dynamics YAML or ROS control configuration to
change anatomy.

**`--anatomy F` labels the output directory/metadata. It does not select or
change the robot's actual synthesis.** The active assembly input and Xacro
determine which SMM is spawned.

### 4.2 Build after source or anatomy-input changes

Use this when C++ code, launch files, source assembly/connectivity YAML,
controller plugin registration or installed resources have changed:

```bash
cd "$WS"

colcon build --packages-select \
  smm_synthesis smm_controllers smm_gazebo_sim

source "$WS/install/setup.bash"
```

If the shared dynamics/kinematics code in smm_screws was changed, rebuild that
package as well using your usual workspace dependency order, then source the
overlay. Do not rebuild over an active simulation. Recheck source/install YAML
consistency afterwards.

If the previously validated revision and the same anatomy are unchanged,
a new build is not needed for each run.

### 4.3 Synthesis options

**Recommended:** use `run_synthesis:=true` in the launch command below.
The launch runs headless synthesis, reads the synthesized active-joint order,
generates the effort-controller configuration and ros2_control Xacro, expands
the robot description, then spawns the robot in Gazebo.

Alternatively, to inspect synthesis before launching Gazebo, run:

```bash
ros2 launch smm_synthesis master_synthesis_ndof.launch.py \
  headless:=true \
  data_dir:="$DATA" \
  xacro_path:="$(ros2 pkg prefix --share smm_synthesis)/$XACRO"
```

Check `ros2 launch smm_synthesis master_synthesis_ndof.launch.py --show-args`
if the launch signature differs.

Inspect the result, particularly the active-joint order:

```bash
ls -lh "$DATA"
cat "$DATA/active_joint_names.yaml"
```

Use `run_synthesis:=false` only if you have verified that the existing
synthesis YAMLs, active-joint order, assembly, Xacro and controller data paths
are mutually consistent. To avoid stale-model errors, the normal procedure for
each newly selected anatomy is to regenerate with `run_synthesis:=true`.

## 5. RIDOSC configuration

### 5.1 Reuse the validated defaults

The preceding validation setup specified the independent defaults file:

```text
~/Downloads/ridosc_rac_off_matched.yaml
```

The successful execution log does not include the launch command or the
contents of the live parameter dump, so verify this file against the original
run’s recorded parameters before claiming an exact reproduction.

Keep it as the reference configuration, or copy it to a dedicated versioned
RIDOSC experiment configuration under your own repository. The name
`rac_off` is incidental: the launch selects **only the RIDOSC profile**.

The values expected in the validated translational profile are:

```yaml
controllers:
  cartesian_robust_inv_dyn:
    kp_position: [300.0, 300.0, 300.0]
    kd_position: [40.0, 40.0, 40.0]
    lambda_position: [15.0, 15.0, 15.0]
    k1_position: [15.0, 15.0, 15.0]
    k2_position: [10.0, 10.0, 10.0]
    tanh_kappa: 1.0

    kp_orientation: [0.0, 0.0, 0.0]
    kd_orientation: [0.0, 0.0, 0.0]
    lambda_orientation: [0.0, 0.0, 0.0]
    k1_orientation: [0.0, 0.0, 0.0]
    k2_orientation: [0.0, 0.0, 0.0]

    task_acceleration_scale: 0.5
    operational_dynamics_method: exact_with_damped_fallback
    operational_damping: 0.05

    hold_initial_position: true
    x_des: []
    xdot_des: []
    orientation_des: []
    fixed_frame: world

    orientation_condition_scaling: true
    condition_soft_limit: 500.0
    condition_hard_limit: 2000.0
    gravity_representation: body
    effort_limit: 80.0
    joint_effort_limits: [80.0, 55.0]
    enforce_velocity_limits: true
    default_velocity_limit: 4.0841
    joint_velocity_limits: [4.0841]
    velocity_soft_margin: 0.25
    velocity_brake_gain: 15.0
    publish_error_state: true
    publish_current_state: true
    publish_desired_state: true
    publish_full_debug_state: true
```

This is an explanatory excerpt, not a complete replacement YAML. Preserve all
other validated settings, including model data paths, velocity-filter settings,
torque limits, topic publication and timing parameters. The exact active
configuration can be recovered from the original run's
`live_controller_parameters.yaml`. Do not pass that ROS parameter dump as a
controller **defaults** file: the generator expects a different schema.

Print the full RIDOSC profile before launching:

```bash
python3 - "$DEFAULTS" <<'PY'
import sys, yaml
with open(sys.argv[1]) as f:
    data = yaml.safe_load(f)
print(yaml.safe_dump(data["controllers"]["cartesian_robust_inv_dyn"],
                     sort_keys=False))
PY
```

If the independent validated defaults file is unavailable, first attempt
to recover the original configuration. Alternatively, generate a new
matched RIDOSC/RIDOSC* configuration using the maintained helper:

```bash
export DEFAULTS="$HOME/Downloads/ridosc_ridosc_star_off_matched.yaml"

python3 "$TASK/make_ridosc_matched_defaults.py" \
  --source "$CTRL/config/controller_defaults.yaml" \
  --out "$DEFAULTS"
```

The helper copies the common controller settings from RIDOSC* into
RIDOSC and disables adaptive gain tuning in the RIDOSC* profile.
It does not modify the source defaults file.

Verify the generated parameters against the previously validated
RIDOSC configuration before claiming an exact reproduction.
Use the same DEFAULTS path in both execution terminals.
No RIDOSC* simulation or comparison is required.

### 5.2 Model consistency and joint limits

The default data folder is `$DATA`. Both profile parameters
`kinematics_data_dir` and `dynamics_data_dir` must resolve to the synthesis
directory being generated. If a separate synthesis directory is used in
future, update both parameters in a *separate* defaults file, and use that same
directory in the launch. The `data_dir` launch argument alone is not proof
that the controller adapters read that directory.

Cartesian position/orientation gains use three components each, irrespective
of active DOF. Joint effort and velocity limits must expand to exactly N
entries in the synthesized active-joint order. In the reviewed generator, `[80.0, 55.0]` means first/rest and `[4.0841]`
expands to all joints. These are configuration conventions, not universal
actuator specifications. Do not reuse the 3-DOF joint
limit assumptions for different actuators/wrist modules. When keeping the same
mechanical modules, verify the limits against actual model limits before
running; keep the validated gains unchanged for the first new-anatomy test.

## 6. Terminal A — Launch Gazebo and RIDOSC

Run Section 3.1 in this terminal. Select the correct anatomy as in Section 4.
Stop previous simulations. For a nominal run, disable the uncertainty harness
environment variables:

```bash
unset SMM_UNCERTAINTY_CASE SMM_UNCERTAINTY_TOOL

ls -l "$WORLD" "$DEFAULTS"
```

Launch:

```bash
ros2 launch smm_gazebo_sim \
  spawn_smm_gazebo_control_with_rviz.launch.py \
  controller_type:=cartesian_robust_inv_dyn \
  controller_defaults_yaml:="$DEFAULTS" \
  run_synthesis:=true \
  data_dir:="$DATA" \
  xacro_path:="$XACRO" \
  world:="$WORLD" \
  initial_joint_positions:="$HOME_Q" \
  activate_controller:=true \
  start_k3d40_force_pipeline:=false \
  start_rqt_plot:=false
```

Keep this terminal open for the entire experiment.

| Argument | Meaning |
|---|---|
| `controller_type` | Selects the RIDOSC plugin and effort-interface configuration |
| `controller_defaults_yaml` | Explicit source defaults file, avoiding a stale installed profile |
| `run_synthesis` | Recompute the robot model before spawning |
| `data_dir` | Generated model/control files directory |
| `xacro_path` | Model of the selected structure and DOF |
| `world` | Actual Gazebo world, identical to the benchmark world |
| `initial_joint_positions` | N active home angles in synthesized joint order |
| `activate_controller` | Activate RIDOSC on startup after spawning |
| `start_k3d40_force_pipeline` | Disabled because this is free motion, not contact control |
| `start_rqt_plot` | Disabled for the benchmark launch |

If launch arguments change, inspect the active installed launch file with:

```bash
ros2 launch smm_gazebo_sim \
  spawn_smm_gazebo_control_with_rviz.launch.py --show-args
```

Wait until synthesis is complete, the robot is spawned and RIDOSC is active.
Confirm the expected anatomy visually. Wait for the robot to reach a stable
initial hold. No benchmark or manual reference publisher should be running yet.

## 7. Terminal B — Verify the live system

Run Section 3.1 again in Terminal B, using exactly the same world, data folder
and settings as Terminal A.

```bash
cd "$TASK"

ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 param get /smm_cartesian_controller joints
ros2 param get /smm_cartesian_controller use_sim_time
ros2 param get /smm_cartesian_controller fixed_frame
ros2 param get /smm_cartesian_controller hold_initial_position
ros2 param get /smm_cartesian_controller kinematics_data_dir
ros2 param get /smm_cartesian_controller dynamics_data_dir

ros2 param get /smm_cartesian_controller kp_position
ros2 param get /smm_cartesian_controller kd_position
ros2 param get /smm_cartesian_controller k1_position
ros2 param get /smm_cartesian_controller k2_position

cat "$DATA/active_joint_names.yaml"
```

Expected controller: `smm_cartesian_controller`, type
`smm_controllers/CartesianRobustInvDynController`, state `active`.

Verify all active joints have position and velocity state interfaces and a
claimed effort command interface. The live joint list must equal the ordered
synthesis list. Confirm both data folders point to the model just generated.

Check feedback (stop any individual echo if no message arrives; investigate
the topic rather than continuing with missing telemetry):

```bash
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once

ros2 topic echo \
  /smm_cartesian_controller/current_cartesian_state --once

ros2 topic echo \
  /smm_cartesian_controller/commanded_torque --once

ros2 topic echo \
  /smm_cartesian_controller/jacobian_singular_values --once
```

The included optional configuration checker validates generated parameter
vector lengths and joint ordering with runtime N:

```bash
python3 "$UP/check_ndof_config.py" \
  --data "$DATA" \
  --dof "$DOF"
```

It is a structural configuration check, not a trajectory or safety
certification. If the update directory is no longer available, the ROS checks
and benchmark preflight still provide the main live validation.

Check the benchmark options:

```bash
python3 cartesian_rectangle_benchmark.py --help
```

The installed script must support `--controller ridosc`. Do not supply
`--adaptive` to RIDOSC. That argument only applies to the RIDOSC* plugin.

## 8. Live preflight without motion commands

For the validated Anatomy F experiment, set:

```bash
SIDE_X=0.05
SIDE_Y=0.05
SIDE_TIME=30.0
DIRECTION=np
PLACEMENT=auto
TRANSIT_TIME=20.0

PREFLIGHT="$TASK/results/anatomy_${ANATOMY}/RIDOSC_preflight_$(date -u +%Y%m%dT%H%M%SZ)"
```

Preflight is recommended before any changed structure, anatomy, home,
trajectory dimensions, world or timing. It reads the live measured home pose,
screens the rectangle and returns without publishing new motion references.
Gazebo and the effort controller must already be running:

```bash
cd "$TASK"

python3 cartesian_rectangle_benchmark.py \
  --controller ridosc \
  --anatomy "$ANATOMY" \
  --world "$WORLD" \
  --side "$SIDE_X" --side-y "$SIDE_Y" \
  --side-duration "$SIDE_TIME" \
  --direction "$DIRECTION" \
  --placement "$PLACEMENT" \
  --transit-duration "$TRANSIT_TIME" \
  --reference-mode trajectory \
  --search-seeds 124 \
  --seed-step 0.3 \
  --out "$PREFLIGHT"
```

**Do not include `--execute` for preflight-only mode.**

Inspect the plan and summary:

```bash
cat "$PREFLIGHT/rectangle_plan.json"
cat "$PREFLIGHT/rectangle_summary.json"
```

Expected messages:

```text
RIDOSC LIVE STATE PASS
SCREEN PASS
Telemetry synchronized.
RIDOSC PREFLIGHT PASS
PREFLIGHT_PASS: No commands published
```

The script checks live controller identity, reference and feedback
interfaces, synthesis joint order, state validity, agreement with independent
URDF FK, joint limits, collisions/separation, Jacobian conditioning, screened
IK continuation and telemetry synchronization. Existing plan bounds and
guards are kept. Do not bypass a failing check to force motion.

Preflight has its own output directory. Execution creates a new directory and
repeats preflight from the current live state; it does not blindly replay a
previous plan. If the robot moves or model files change after screening, repeat
the checks.

## 9. Execute the validated rectangle

With Terminal A still running, use the same task parameters in Terminal B:

```bash
cd "$TASK"

RID="$TASK/results/anatomy_${ANATOMY}/RIDOSC_$(date -u +%Y%m%dT%H%M%SZ)"

python3 cartesian_rectangle_benchmark.py \
  --controller ridosc \
  --anatomy "$ANATOMY" \
  --world "$WORLD" \
  --side "$SIDE_X" --side-y "$SIDE_Y" \
  --side-duration "$SIDE_TIME" \
  --direction "$DIRECTION" \
  --placement "$PLACEMENT" \
  --transit-duration "$TRANSIT_TIME" \
  --reference-mode trajectory \
  --search-seeds 124 \
  --seed-step 0.3 \
  --out "$RID" \
  --execute --plot
```

For Anatomy F, these options reproduce the settings used in the successful
trial, including the default auto placement and default 20 s transit duration.
In the recorded run no approach/return transit was necessary: the start was the
home position and the rectangle lasted 120 simulation seconds, followed by
settling. Other anatomies may need a screened approach and return segment;
their full duration may exceed the nominal 4 × side duration.

During motion the script reports TCP error and Jacobian condition number.
The four rectangle sides are followed by final hold. Wait for:

```text
PASS: Complete screened rectangle, returned to home and settled
```

A screen/preflight PASS alone is not a completed execution PASS.

Immediately after execution, while Gazebo is still running, save the live ROS
configuration and the defaults used:

```bash
ros2 param dump /smm_cartesian_controller \
  > "$RID/live_controller_parameters.yaml"

cp "$DEFAULTS" "$RID/controller_defaults_used.yaml"
```

Do not alter parameters between execution and the dump. Optionally save the
installed input files and robot source/installed revision information alongside
the results (see Section 12).

Stop Gazebo normally with Ctrl+C in Terminal A after saving the results.
For a fresh experiment, use a fresh output directory and restart the
simulation from the intended initial configuration. Do not reuse a completed
directory.

## 10. Experiment parameters for a different task

Current benchmark arguments (check `--help` if the script has changed):

| Parameter | Meaning / supported values |
|---|---|
| `--anatomy` | Result metadata label, e.g. F, A, B; not a model selector |
| `--world` | Exact SDF file used in Gazebo |
| `--side` | X length, 0.05–0.20 m |
| `--side-y` | Y length, 0.05–0.20 m; defaults to X length |
| `--side-duration` | Per-side duration, 5–30 simulation s |
| `--transit-duration` | Approach/return duration per required transit, 10–60 s |
| `--direction` | `pp`, `pn`, `np`, `nn`, or `auto` |
| `--placement` | `auto` (search permitted), `home` (start at home when no explicit anchor is supplied) |
| `--start-xyz X Y Z` | Explicit anchor in world metres; disables translation anchor search; must still screen |
| `--search-seeds` | Number of candidate seeds, 1–124 |
| `--seed-step` | Search spacing, 0.1–0.6 rad |
| `--reference-mode` | `trajectory` recommended; optional pose/velocity modes are different experiments |
| `--startup-timeout` | Maximum wait for startup, wall seconds; default 240 |
| `--out` | Fresh result directory, created by benchmark |
| `--execute` | Enable actual motion after successful preflight |
| `--plot` | Generate plots from recorded execution samples |

Rectangle direction conventions in world XY coordinates:

```text
pp = (+X, +Y)      pn = (+X, -Y)
np = (-X, +Y)      nn = (-X, -Y)
auto = screen allowed candidate directions
```

The script's planner screens each candidate before execution. For an unfamiliar
anatomy, begin with a small rectangle and slow motion:

```bash
SIDE_X=0.05
SIDE_Y=0.05
SIDE_TIME=30.0
DIRECTION=auto
PLACEMENT=auto
TRANSIT_TIME=20.0
```

These settings are an initial test choice, not a guarantee of feasibility.
Choose a different initial configuration using model/geometry screening if
necessary. Do not keep changing controller gains merely to make a task pass.

## 11. Reuse for any other synthesized SMM

### 11.1 Another 3-DOF anatomy or structure

1. Stop Gazebo and any reference publishers.
2. Select the authoritative new assembly/connectivity inputs in
   `smm_synthesis`; rebuild/re-source as needed.
3. Set ANATOMY to the correct result label in both terminals.
4. Choose a feasible three-element HOME_Q in actual synthesized joint order.
   The validated Anatomy F home is not universally safe.
5. Keep the 3-DOF Xacro for a compatible 3-DOF assembly; use the corresponding
   new Xacro if you developed a different compatible 3-DOF structure.
6. Regenerate with `run_synthesis:=true` and keep the adapters on that same
   data directory. Verify the actual generated active joints, effort/velocity
   limits and nominal model; keep the controller gains frozen initially.
7. Launch, verify live state and run preflight-only with automatic direction
   and placement.
8. Execute only after screening passes, and record the selected rectangle
   anchor, direction, timing and actual synthesis model.

Example variable selection, after selecting your actual Anatomy B inputs:

```bash
export ANATOMY="B"
export DOF=3
export XACRO="urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro"

# Interactive: enter the screened 3-axis home as a YAML list in radians.
read -r -p 'Enter the selected three-joint home [q1,q2,q3]: ' HOME_Q
export HOME_Q
```

Run the launch in Section 6 with those variables, and repeat Sections 7–9
with the same label and appropriate task parameters. This avoids guessing a
home pose for a different anatomy. For the task script's current live path,
the active joint names are read from the controller and synthesized data,
not fixed to the historical example names. Its offline URDF screening path
still uses the archived 3-joint name list.

### 11.2 Future 4-, 5- and 6-DOF SMMs

The same controller plugin and launch architecture are intended to be reused.
For full N-DOF verification, the following must be true:

| Component | Requirement |
|---|---|
| Synthesis | Correct N-joint assembly, URDF, active joint order and dynamic data |
| Controller | Runtime N-dimensional effort, state and selected task arrays |
| Initial configuration | N screened angles, in synthesis order |
| Joint limits | N values appropriate for the actual actuators |
| Operational Jacobian | Selected N × N task mapping has adequate rank/conditioning |
| Orientation | Intentional angular feedback gains for selected orientation components |
| Task | Dimension-aware reference generator, IK planner, geometry checks, logs and evaluation |

For a future 6-DOF test, the intended Xacro is
`urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro`. The shared model factories currently support pseudojoint counts of 0, 2, 3, 4, 5 and 6; exactly one pseudojoint is not implemented in the reviewed adapters.
Active DOF and pseudojoint count are separate quantities. The current 6-DOF Xacro
and actual assembly inputs must be checked before activation. Prepare a
dedicated six-joint defaults file, including appropriate orientation gains and
actuator limits; supply six model-screened initial joint positions. Reuse the
same launch argument pattern in Section 6, with the correct Xacro, defaults and
home, then check generated/live configuration with `--dof 6`. First validate
stationary hold and finite, consistent full pose telemetry in simulation.
Do not use the 3-DOF benchmark for six-joint movement.

For 4/5 DOF the future structure definitions and appropriate task selection are
still to be established. In the current selected-task architecture, angular
components are added after the three translation components. Some anatomies
may require different angular components; simply having a full 6 × N Jacobian
does not ensure that its first N rows have full rank.

**Status:** only Anatomy F, 3-DOF translation, has a confirmed live RIDOSC
execution in this guide. N-DOF configuration/analysis support is distinct
from live N-DOF pose and trajectory validation. A generic screened motion
benchmark remains a separate development milestone.

## 12. Results, plots and reproducibility

Each full execution has a fresh result folder, for example:

```text
results/anatomy_F/RIDOSC_<UTC timestamp>/
├── rectangle_summary.json
├── rectangle_plan.json
├── rectangle_plan.csv
├── rectangle_tracking.csv
├── rectangle_diagnostics.jsonl
├── rectangle_tracking.png
├── rectangle_xy.png
├── live_robot.urdf
├── world.sdf
├── synthesis_snapshot/
├── live_controller_parameters.yaml
└── controller_defaults_used.yaml
```

The first set of artifacts is written by the benchmark; the last two files
are saved explicitly using Section 9. Details can differ on an aborted run.
If transit is needed, the plan includes transit stages. Stroke metrics refer
to the rectangle side stages; whole-task peak effort/condition can also
include other recorded stages.

Inspect results:

```bash
cat "$RID/rectangle_summary.json"
cat "$RID/rectangle_plan.json"
head -n 5 "$RID/rectangle_tracking.csv"
ls -lh "$RID"
```

Print the benchmark's official summary metrics, rather than estimating them
from the console:

```bash
python3 - "$RID/rectangle_summary.json" <<'PY'
import json, sys
with open(sys.argv[1]) as f:
    d = json.load(f)
for key in ("result", "reason", "anatomy", "joint_names",
            "initial_q_rad", "stroke_metrics",
            "max_abs_torque_Nm", "peak_condition",
            "wall_duration_s"):
    if key in d:
        print(f"{key}: {d[key]}")
print("plan_duration_s:", d.get("offline_plan", {}).get("duration_s"))
PY
```

Open the standard plots:

```bash
xdg-open "$RID/rectangle_xy.png"
xdg-open "$RID/rectangle_tracking.png"
```

These show the planned/measured XY path, tracking error, final commanded
joint efforts and Jacobian conditioning. Torque telemetry is a command
quantity, not measured motor torque or electrical energy.

If the CSV already exists and only plot generation failed, replot the same
recorded samples without rerunning the robot:

```bash
cd "$TASK"
python3 - "$RID/rectangle_tracking.csv" <<'PY'
import sys
from pathlib import Path
from cartesian_rectangle_benchmark import plot
plot(Path(sys.argv[1]))
PY
```

For complete research provenance, keep the exact result folder, source assembly
and connectivity, controller configuration and source revision. For example
at the end of a nominal 3-DOF run:

```bash
cp "$SYN/config/yaml/3dof/assembly_3dof.yaml" \
   "$RID/source_assembly_3dof.yaml"
cp "$SYN/config/yaml/3dof/connectivity_3dof.yaml" \
   "$RID/source_connectivity_3dof.yaml"

git -C "$CTRL" rev-parse HEAD > "$RID/controller_git_revision.txt"
git -C "$CTRL" diff HEAD > "$RID/controller_source_diff.patch"
git -C "$SYN" rev-parse HEAD > "$RID/synthesis_git_revision.txt"
git -C "$SYN" diff HEAD > "$RID/synthesis_source_diff.patch"
git -C "$SIM" rev-parse HEAD > "$RID/simulation_git_revision.txt"
git -C "$SIM" diff HEAD > "$RID/simulation_source_diff.patch"
```

Use these Git steps where the packages are in Git and record the *actual*
running build provenance. They do not automatically prove that source matches
the installed binary, and Git diffs omit untracked files. Archive any
untracked inputs or scripts used. Ensure the source files archived are the
same ones used by the installed Xacro; do not copy a later modified assembly
into an earlier run.

## 13. Useful ROS topics and diagnostics

Namespace: `/smm_cartesian_controller`.

| Topic suffix | Purpose |
|---|---|
| `desired_cartesian_trajectory` | Input reference, streamed pose/twist/acceleration |
| `desired_cartesian_pose` | Input pose-only reference |
| `desired_cartesian_state` | Desired-state feedback; not a reference command input |
| `applied_cartesian_setpoint` | Feedback for the trajectory setpoint applied by the controller |
| `current_cartesian_state` | Current measured/model-derived TCP pose |
| `nominal_wrench` | Nominal operational dynamics contribution |
| `robust_wrench` | Fixed robust operational feedback contribution |
| `sliding_variable` | Selected task-space sliding variable |
| `task_torque` | Raw joint effort before velocity/effort limits |
| `gravity_torque` | Mapped operational gravity contribution, already part of nominal effort |
| `commanded_torque` | Final effort command after existing filters/limits |
| `jacobian_singular_values` | Singular values of selected task Jacobian |

Inspect actual topic types and publication rates if needed:

```bash
ros2 topic list | grep smm_cartesian_controller
ros2 topic info /smm_cartesian_controller/commanded_torque
ros2 topic hz /smm_cartesian_controller/commanded_torque
```

The benchmark uses simulation time; its archived reference streaming target is
50 Hz, while the planner samples at 100 Hz. The controller update rate may
differ. The asynchronous ROS diagnostics and benchmark samples are not a
guaranteed synchronized per-control-cycle measurement.

## 14. Troubleshooting and simulation precautions

| Symptom | Action |
|---|---|
| `ERROR: Missing empty SDF` | Re-run Section 3.1 in the benchmark terminal. Use `echo "$WORLD"` and `ls -l "$WORLD"`. Match the running Gazebo world. |
| Defaults file missing | Recover the validated defaults file; do not silently revert to the old 5/5 robust gains. |
| Wrong controller or controller inactive | Check launch selection, installed plugin, build and `ros2 control list_controllers`. |
| Unknown `--controller ridosc` | Confirm the installed benchmark revision; do not substitute the `ridosc_star` argument. |
| Kinematics/dynamics mismatch | Verify both model directories, active names/order, assembly and Xacro; regenerate from consistent inputs. |
| `Expected 3 active joints` | This rectangle benchmark is still 3-DOF. Do not modify the check to bypass unsupported motion. |
| Stale telemetry/synchronization error | Check clock, topic publishers, controller state, simulation load and timing. |
| Jacobian or screening failure | Choose a better screened home/anchor/direction or suitable rectangle, not artificially relaxed limits. |
| Effort, tracking or joint-margin guard trips | Stop/pause Gazebo immediately and diagnose using the saved run data. |
| Output directory already exists | Choose a new timestamped output folder. Do not overwrite or delete the successful original results. |
| Plot generation error | Preserve the CSV and run the replot command. |
| Uncertainty world/experiment mismatch | For nominal tests use a nominal SDF and unset the uncertainty variables; omit `--uncertainty-case`. |

For new nominal trials, leave the original tracking safeguards enabled. The
reviewed benchmark uses a 5 mm TCP error guard, a 0.05 rad joint tracking guard,
a Jacobian condition limit of 100 and a runtime speed cap of 0.30 rad/s;
other model and timing checks also apply. Verify these against your current
script if it has been modified. Screening and sampled guards are not
certified safety systems.

**If the benchmark aborts after commanding motion, stop or pause Gazebo
immediately.** The last effort-controller reference can remain active after
the Python publisher stops. A corrected controller error/deactivation may
request zero effort, but zero effort is not a gravity-supporting or safe stop.

Do not run this simulation benchmark on hardware. No other node should publish
competing Cartesian targets while it executes.

---

## 15. Quick execution checklist

- [ ] Correct assembly/connectivity and Xacro selected.
- [ ] Validated RIDOSC defaults available and model data paths agree.
- [ ] ROS 2 overlay sourced in both terminals.
- [ ] Exact nominal world path defined in both terminals.
- [ ] Screened initial configuration in active-joint order.
- [ ] Gazebo launched, synthesis complete, RIDOSC active and holding.
- [ ] Live joint/effort and TCP feedback valid.
- [ ] Preflight-only PASS (especially for a changed anatomy).
- [ ] Full execution PASS and plot files generated.
- [ ] Live parameters, defaults and model/source provenance archived.
- [ ] Simulation stopped after the run.

**Development checkpoint:** RIDOSC 3-DOF Anatomy F execution is confirmed.
No RIDOSC/RIDOSC*-OFF comparison is required for this guide. Proceed with
controller/benchmark N-DOF validation when the appropriate structures and
pose task pipeline are ready.
