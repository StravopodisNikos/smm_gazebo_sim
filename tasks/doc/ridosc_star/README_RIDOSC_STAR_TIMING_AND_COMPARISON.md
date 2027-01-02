# RAC — Adaptive torque timing correction and reproducible ON/OFF comparison

**Package:** `smm_gazebo_sim`  
**Controller package:** `smm_controllers`  
**Controller plugin:** `smm_controllers/CartesianRobustInvDynStarController`  
**Controller instance:** `/smm_cartesian_controller`  
**Controller selection:** `cartesian_robust_inv_dyn_star`  
**Benchmark:** `tasks/free_motion/cartesian_rectangle_benchmark.py`  
**Validation:** Anatomy F, 3 active DOF, experiment D, 28 December 2026.

This is the second RAC guide. It supplements the [original RAC README](README.md), which documents the basic controller and free-motion task. This document describes the corrected adaptive-wrench implementation, the complete simulation experiment with dynamic uncertainty and seeded random joint disturbances, and the reproducible ON/OFF comparison pipeline.

The research objective is to establish whether a controller maintains
satisfactory tracking across different SMM structures, anatomies and
uncertain operating conditions, without manual anatomy-specific retuning.
RIDOSC* adapts robust feedback gains rather than estimating a dynamic
parameter vector. Regressor-based parameter adaptation belongs to the
separate RAC controller family, comprising RA-IDOSC and RA-IC.

> **Scope:** Gazebo simulation only. The validated task here is a 3-DOF translational rectangle. The uncertainty generator and joint-space comparison code use runtime joint counts, but this does not establish 4-, 5-, or 6-DOF Cartesian task feasibility or hardware safety. On any benchmark abort, stop/pause Gazebo immediately; an effort controller may retain its last command.

## 1. Controller formulation and timing correction

For the selected nonredundant operational-space task, with desired-minus-actual tracking errors,

```math
e=x_d-x,\qquad e_v=\dot{x}_d-\dot{x},\qquad s=e_v+\Lambda e.
```

For the translational task, the current trajectory-aware nominal acceleration and wrench are

```math
a_{ref}=\ddot{x}_d+\alpha(K_pe+K_de_v),
\qquad F_{nom}=M_x a_{ref}+C_x+G_x.
```

The fixed robust, adaptive and commanded torques are

```math
F_{rob}=K_1s+K_2\tanh(\kappa s),
\qquad F_{ad}=\rho\odot\tanh(\kappa s).
```

```math
\tau_{raw}=J_x^T(F_{nom}+F_{rob}+F_{ad}).
```

Here the controller's existing operational-dynamics method (including its configured damped fallback), orientation conditioning where applicable, velocity protection and effort limiting remain unchanged. The final commanded effort is the raw effort after the configured protections. The adaptive law is component-wise:

```math
\dot{\rho}_i=\gamma_i\max(|s_i|-\delta,0)-\sigma_i\rho_i,
\qquad \rho_{min,i}\leq\rho_i\leq\rho_{max,i}.
```

The deadzone `adaptive_deadzone` is intentionally **retained**. When the sliding error magnitude is within the deadzone, the adaptation growth term vanishes; leakage still acts, and the accumulated gain need not instantly be zero. The deadzone is not an output-wrench switch. The adaptation rate, leakage, projection bounds, fixed robust gains and nonlinear slope are unchanged.

### 1.1 Original implementation problem

The previous implementation reset `adaptive_wrench_` before checking the controller update period:

```cpp
adaptive_wrench_.setZero();

if (!adaptive_enabled_) {
    return;
}

if (dt <= 0.0 || !std::isfinite(dt)) {
    return;
}
```

For a zero-duration cycle, it therefore froze the adaptive state **and** returned an artificially zero corrective wrench. The observed original RAC ON plots had abrupt drops in adaptive wrench despite smoothly evolving rho, and much larger torque variation. This code path provided a plausible numerical cause.

### 1.2 Current implementation

Source:

```text
smm_controllers/src/cartesian_space/cartesian_robust_id_star_controller.cpp
```

The active controller receives the true period from its C++ `update(time, period)` method via `update_period_sec_ = period.seconds()`. The correction is contained in `updateAdaptiveWrench(double dt)`: integrate only for a valid positive period, but evaluate the algebraic adaptive wrench even when no integration is possible.

```cpp
void CartesianRobustInvDynStarController::updateAdaptiveWrench(
    const double dt)
{
    adaptive_wrench_.setZero();

    if (!adaptive_enabled_) {
        return;
    }

    if (adaptive_rho_.size() != sliding_variable_.size() ||
        adaptive_wrench_.size() != sliding_variable_.size() ||
        adaptive_gain_.size() != sliding_variable_.size() ||
        adaptive_leakage_.size() != sliding_variable_.size() ||
        adaptive_rho_min_.size() != sliding_variable_.size() ||
        adaptive_rho_max_.size() != sliding_variable_.size())
    {
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(),
            *get_node()->get_clock(),
            1000,
            "Adaptive wrench skipped because vector sizes are inconsistent.");
        return;
    }

    const bool valid_period = std::isfinite(dt) && dt > 0.0;

    if (!std::isfinite(dt) || dt < 0.0) {
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(),
            *get_node()->get_clock(),
            1000,
            "Invalid adaptive integration period.");
    }

    for (Eigen::Index i = 0; i < sliding_variable_.size(); ++i)
    {
        if (valid_period)
        {
            const double abs_s = std::abs(sliding_variable_(i));

            // Preserve the adaptation deadzone.
            const double drive =
                std::max(abs_s - adaptive_deadzone_, 0.0);

            const double rho_dot =
                adaptive_gain_(i) * drive
                - adaptive_leakage_(i) * adaptive_rho_(i);

            // Explicit Euler integration and projection.
            adaptive_rho_(i) += dt * rho_dot;
            adaptive_rho_(i) = std::clamp(
                adaptive_rho_(i),
                adaptive_rho_min_(i),
                adaptive_rho_max_(i));
        }

        // Wrench evaluation does not depend on dt.
        adaptive_wrench_(i) = adaptive_rho_(i) *
            std::tanh(tanh_kappa_ * sliding_variable_(i));
    }
}
```

The discrete update for positive periods is unchanged:

```math
\rho_i[k+1]=\operatorname{clip}\left(
\rho_i[k]+\Delta t[\gamma_i\max(|s_i[k]|-\delta,0)-\sigma_i\rho_i[k]],
\rho_{min,i},\rho_{max,i}\right).
```

| Condition | State update | Wrench output |
|---|---|---|
| Adaptation OFF | No integration | Zero adaptive wrench |
| Finite positive dt, adaptation ON | Integrate and project rho | Evaluate using current rho and sliding variable |
| dt = 0, adaptation ON | Retain rho | Evaluate using retained rho and current sliding variable |
| Negative/nonfinite dt, adaptation ON | Retain rho; issue throttled warning | Evaluate using retained rho and current sliding variable, as in the validated simulation correction |

Genuinely invalid periods require a separate hardware-level fault policy; this simulation change does not certify safe behavior under corrupted timing or feedback. Do not substitute an invented nominal dt for an invalid measured period.

The corrected function loops over the runtime task-space dimension. No joint-specific constants, new filters, new parameters, changes to the robust gains or changes to the deadzone were introduced.

### 1.3 Rebuild and source

Stop the complete Gazebo launch before building. Use the same install mode as the existing workspace (example for symlink install):

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
colcon build --packages-select smm_controllers --symlink-install
source install/setup.bash
```

Verify that the corrected function is in your source and that the active overlay is the intended one. A successful build alone does not establish that the generated controller configuration or running simulator uses the intended parameters.

```bash
ros2 pkg prefix smm_controllers
grep -n -A 70 '::updateAdaptiveWrench(' \
  ~/ros2_ws/src/smm_class_pkgs/smm_control/smm_controllers/src/cartesian_space/cartesian_robust_id_star_controller.cpp
```

## 2. Prerequisites and package structure

- ROS 2 Kilted and Gazebo Ionic (gz-sim9).
- Existing working SMM synthesis, kinematics/dynamics, controller and visualization packages.
- Current trajectory-aware RAC benchmark, 50 mm rectangle support and telemetry synchronization fixes.
- N-DOF schema-3 uncertainty harness, including the independent Gazebo disturbance system library.
- Python 3, NumPy, SciPy, PyYAML, Matplotlib and ROS 2 Python dependencies.
- The standalone OFF/ON analysis script `compare_smm_uncertainty.py`. It does not require ROS or pandas when processing saved data.

Relevant source layout:

```text
smm_control/
├── smm_controllers/
│   ├── config/controller_defaults.yaml
│   └── src/cartesian_space/cartesian_robust_id_star_controller.cpp
└── smm_gazebo_sim/
    ├── launch/
    │   ├── spawn_smm_gazebo_control.launch.py
    │   └── spawn_smm_gazebo_control_with_rviz.launch.py
    ├── worlds/smm_empty_world_rtf075.sdf
    └── tasks/
        ├── doc/ridosc_star/
        │   ├── README.md
        │   └── README_RIDOSC_STAR_TIMING_AND_COMPARISON.md
        └── free_motion/
            ├── cartesian_rectangle_benchmark.py
            ├── cartesian_rectangle_plan.py
            ├── cartesian_model.py
            ├── smm_uncertainty.py
            ├── compare_smm_uncertainty.py
            ├── uncertainty_plugin/
            │   ├── CMakeLists.txt
            │   ├── joint_disturbance.cpp
            │   ├── disturbance_profile.hpp
            │   ├── check_pair.py
            │   └── build/libsmm_joint_disturbance.so
            └── results/                  # generated; not source
```

### 2.1 Common environment (each new terminal)

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash

ROOT="$HOME/ros2_ws/src/smm_class_pkgs"
CTRL="$ROOT/smm_control/smm_controllers"
SIM="$ROOT/smm_control/smm_gazebo_sim"
TASK="$SIM/tasks/free_motion"
DATA="$ROOT/smm_data/synthesis/yaml"
DEFAULTS="$CTRL/config/controller_defaults.yaml"
cd "$TASK"

python3 -c 'import numpy, scipy, yaml, matplotlib, rclpy; print("Dependencies OK")'
```

The recipe below assumes the successful versions of these tools are already installed. Check before running:

```bash
ls -l smm_uncertainty.py compare_smm_uncertainty.py \
  uncertainty_plugin/check_pair.py \
  uncertainty_plugin/build/libsmm_joint_disturbance.so

python3 smm_uncertainty.py --help
python3 cartesian_rectangle_benchmark.py --help
python3 compare_smm_uncertainty.py --help
```

### 2.2 One-time uncertainty harness installation, if not already present

Use the schema-3 distribution `smm_uncertainty_ndof_update.tar.gz`, not the earlier pulse/random prototypes. Skip these commands on a working installation. For a fresh install, follow its own README, check the exact source anchors, and review its changes:

```bash
cd ~/Downloads
tar -xzf smm_uncertainty_ndof_update.tar.gz
python3 smm_uncertainty_ndof_update/install.py --sim "$SIM" --check
```

Proceed with installation only if the check succeeds. An anchor mismatch means the local sources need review; never overwrite a newer benchmark with an older one simply to make the installer succeed.

```bash
python3 smm_uncertainty_ndof_update/install.py --sim "$SIM"
cd "$SIM"
git diff --stat

P="$TASK/uncertainty_plugin"
cmake -S "$P" -B "$P/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$P/build" -j2
ls -lh "$P/build/libsmm_joint_disturbance.so"

cd ~/ros2_ws
colcon build --packages-select smm_gazebo_sim --symlink-install
source install/setup.bash
```

Copy the existing `compare_smm_uncertainty.py` analysis script into `$TASK` if it is not already there. If your local archive/checker differs from the schema-3 release, use the installed tool's help and documentation. Do not rebuild the disturbance plugin or edit the uncertainty script during an ON/OFF campaign: a prepared case records their hashes and refuses changed implementations.

## 3. Uncertain operating conditions

The disturbance experiment provides two independent sources of uncertainty:

1. **Static mass/inertia mismatch.** After nominal synthesis and URDF expansion, a copy of the robot description is perturbed for Gazebo. Each positive-mass link has its mass and six inertia components multiplied by a common scale. In random mode the factor is uniformly drawn from the specified percentage interval about one, using a fixed mass seed. COM, geometry, joint axes, limits and nominal synthesis YAML are not changed. The controller does not receive the perturbed physical parameters. This is a fixed-geometry density perturbation, not an arbitrary error in the whole dynamics matrix.
2. **External joint disturbances.** The Gazebo world system applies bounded random pure couples to the parent/child links along the actual moving axes of the active revolute joints. It does not overwrite the controller's effort interface. Targets are generated independently for each joint index from a separate disturbance seed and smoothly interpolated at physics steps using cosine easing. The disturbance is independent of task geometry, position, error, controller type and adaptation. It starts at the planned task start and fades to zero at task end; it is not white noise or a contact force.

The ordered `active_joint_names.yaml` from synthesis defines N and the channel order. Pass one amplitude to broadcast to every active joint or exactly N amplitudes in that order. The current disturbance plugin supports revolute/continuous joints. A prismatic joint would need a generalized-force extension.

### 3.1 Reuse the validated Anatomy F experiment D

This is the preferred route for reproducing the results in Section 9. Use the existing case (do not regenerate it, change its contents, or move it).

```bash
cd "$TASK"
export CASE="$TASK/results/anatomy_F/uncertainty_F_D"
export SMM_UNCERTAINTY_CASE="$CASE"
export SMM_UNCERTAINTY_TOOL="$TASK/smm_uncertainty.py"

cat "$CASE/case.json"
test -f "$CASE/world.sdf"
```

The case JSON is the authoritative record of percentage, mass mode, both seeds, disturbance interval, torque bounds and world/plugin/tool hashes. The observed disturbance bounds for the validated three joints were 0.004, 0.020 and 0.010 Nm; recover the exact experiment settings from the saved case, not from a plotted trace. Use the preserved Anatomy F synthesis inputs and controller YAML from the successful experiment.

If this case was already used, fully stop Gazebo and run the reset procedure in Section 5.3 before launching.

### 3.2 Prepare a new case (different level, seed or anatomy)

The following is a configurable **example** for 3 active joints. The seed and settings here are specifically an example, not a reconstruction of an unavailable original case JSON. If reproducing D on another machine, recreate a new local case from the complete archived configuration and check its actual plant and disturbance realizations. Absolute paths embedded in the case/world can differ after relocation.

```bash
cd "$TASK"
export CASE="$TASK/results/anatomy_F/uncertainty_F_U10_M42_D1234"
export SMM_UNCERTAINTY_CASE="$CASE"
export SMM_UNCERTAINTY_TOOL="$TASK/smm_uncertainty.py"

python3 "$SMM_UNCERTAINTY_TOOL" prepare \
  --out "$CASE" \
  --world "$SIM/worlds/smm_empty_world_rtf075.sdf" \
  --plugin "$TASK/uncertainty_plugin/build/libsmm_joint_disturbance.so" \
  --mass-percent 10 --mass-mode random --mass-seed 42 \
  --joint-amplitudes 0.004 0.020 0.010 \
  --disturbance-seed 1234 --disturbance-update-s 1.0

cat "$CASE/case.json"
```

| Option | Meaning |
|---|---|
| `--out` | Fresh, nonexistent case directory. |
| `--mass-percent` | Maximum percentage perturbation in random mode; zero disables model mismatch. |
| `--mass-mode random` | Independent fixed factors per link. |
| `--mass-mode positive` | Systematic positive scaling rather than random uncertainty. |
| `--mass-seed` | Seed of the mass/inertia perturbation. |
| `--joint-amplitudes` | Maximum magnitude (Nm), not actual peak or RMS; one value or N values. Zero disables disturbance. |
| `--disturbance-seed` | Independent seed of the random torque targets. |
| `--disturbance-update-s` | Time between random targets in simulation seconds; affects temporal correlation. |
| `--world` | Original empty benchmark world, not a generated uncertainty world. |
| `--plugin` | Absolute path to the built Gazebo disturbance system. |

For a different anatomy, select its synthesis input and stable, screened initial pose before launching. The name supplied to `--anatomy` is a result label; it does not replace correct anatomy synthesis. For N-DOF disturbance verification, use a single amplitude or exactly N values. The rectangle planner itself is still a 3-DOF translational benchmark.

To isolate model mismatch, set amplitudes to zero; to isolate random disturbances, set mass percentage to zero; for a nominal comparison, set both to zero while retaining the same instrumentation. Ramp experimental severity gradually and record failures; the CLI bounds are not safety-certified limits.

## 4. Set the controller configuration

Edit the **source** file:

```text
smm_controllers/config/controller_defaults.yaml
```

In its existing `cartesian_robust_inv_dyn_star` section, change only `adaptive_enabled` between OFF and ON. Preserve the successful nominal and robust gains, adaptation gain, leakage, deadzone, projection bounds, nonlinear slope, acceleration scaling, dynamics method and protective limits. Do not change the deadzone to zero for this correction.

For OFF:

```yaml
adaptive_enabled: false
```

For ON:

```yaml
adaptive_enabled: true
```

The launch example below explicitly passes the source YAML. Otherwise the launch normally uses the installed defaults. Keep the source, installed and generated configuration roles distinct; do not hand-edit `generated_smm_controllers.yaml` as a persistent change.

`--adaptive on/off` on the Python benchmark checks the live controller's configured value; it **does not** toggle the controller. After changing the mode, completely respawn. The comparison uses the same RAC plugin with adaptation disabled or enabled; RAC OFF is a robust-only ablation, not an independent run of the separate RIDOSC plugin.

Record the current controller source revision/diff and complete active parameter set. The benchmark checker compares recorded parameters but does not prove that the loaded controller binaries are identical. In regular OFF/ON campaigns use the same corrected build for both modes. The historical comparison in Section 9 uses the original OFF baseline because the correction executes only when adaptation is enabled; document that build difference.

## 5. Execute a complete ON/OFF pair

The terminal commands below use the existing case D. For a newly prepared case, use its exact absolute path consistently in every terminal. Keep the same anatomy, initial configuration, gains, simulator physics, reference mode, physical plant and random disturbance profile. Do not run two Gazebo sessions sharing one case.

### 5.1 Terminal A — launch Gazebo and RViz

Run Section 2.1 in the terminal, then set the case path:

```bash
export CASE="$TASK/results/anatomy_F/uncertainty_F_D"
export SMM_UNCERTAINTY_CASE="$CASE"
export SMM_UNCERTAINTY_TOOL="$TASK/smm_uncertainty.py"
```

For the first run set `adaptive_enabled: false` in the source defaults. If the case contains prior runtime artifacts, reset it first (Section 5.3).

```bash
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py \
  controller_type:=cartesian_robust_inv_dyn_star \
  controller_defaults_yaml:="$DEFAULTS" \
  run_synthesis:=true \
  data_dir:="$DATA" \
  xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
  world:="$CASE/world.sdf" \
  initial_joint_positions:="[0.1,0.1,-0.1]" \
  activate_controller:=true \
  start_k3d40_force_pipeline:=false \
  start_rqt_plot:=false
```

The launch performs synthesis, generates the ROS 2 effort controller configuration, expands the URDF, creates the perturbed plant description and spawns the robot. The K3D40 contact-force pipeline is unnecessary in this free-motion experiment.

Wait for startup, active controller and the disturbance system's `READY` status. In a separate sourced terminal, with the same case variables:

```bash
ros2 control list_controllers
ros2 param get /smm_cartesian_controller use_sim_time
ros2 param get /smm_cartesian_controller adaptive_enabled
ros2 param get /smm_cartesian_controller adaptive_deadzone

cat "$CASE/status"
cat "$CASE/joints.tsv"
cat "$CASE/live_link_inertia.csv"
```

Check the actual generated controller YAML at `$DATA/generated_smm_controllers.yaml` when needed. The expected live controller mode for the first run is OFF. Do not proceed if the system is not ready.

### 5.2 Terminal B — execute RAC OFF

Run the common environment commands from Section 2.1 first.

```bash
CASE="$TASK/results/anatomy_F/uncertainty_F_D"
cd "$TASK"

python3 cartesian_rectangle_benchmark.py \
  --anatomy F \
  --adaptive off \
  --world "$CASE/world.sdf" \
  --uncertainty-case "$CASE" \
  --side 0.05 \
  --side-duration 30.0 \
  --direction np \
  --reference-mode trajectory \
  --search-seeds 124 \
  --seed-step 0.3 \
  --execute --plot
```

The explicit `--controller ridosc_star` is optional in the current shared RAC/RIDOSC benchmark (RAC is default).

| Argument | Meaning |
|---|---|
| `--anatomy F` | Result label for the synthesized anatomy. |
| `--adaptive off/on` | Required live mode, not a mode setter. |
| `--world` | The generated case world; must match the one actually launched. |
| `--uncertainty-case` | Enables synchronized disturbance arming, logging and validation. |
| `--side 0.05` | 50 mm side; square if no separate side-y is supplied. |
| `--side-duration 30.0` | 30 simulation seconds per side. The home-start square is 120 s total. Optional approach/return transits increase total duration. |
| `--direction np` | The existing planner's negative-X/positive-Y direction selection. |
| `--reference-mode trajectory` | Stream Cartesian trajectory samples with position, velocity and acceleration fields. |
| `--search-seeds 124`, `--seed-step 0.3` | Search candidate configuration seeds with the specified count and grid spacing (rad). |
| `--execute` | Authorizes motion after preflight; omit for planning/preflight only. |
| `--plot` | Generate standard single-run plots. |

The runner checks live state, screens the complete task, waits for synchronized telemetry, arms the random disturbance profile, executes the planned trajectory and checks final settling. Save the printed `RESULTS:` absolute directory. A screening pass alone is not an execution pass.

For future paired experiments, if home-derived starts vary materially, consider supplying the exact planned start with `--start-xyz X Y Z` to **both** runs and reviewing the resulting screened approach and return. Do not enter rounded console pose values, or mix a fixed-start plan with a home-derived plan in a comparison. The checker will reject materially different references.

### 5.3 Stop and reset the case

Stop the **entire** Gazebo/RViz launch with Ctrl+C and wait for Gazebo to exit. Do not reset while the recorded plugin process is still alive.

```bash
cd "$TASK"
python3 smm_uncertainty.py reset --case "$CASE"
```

The reset operation archives previous runtime artifacts in `$CASE/history/<UTC timestamp>/`. It preserves the immutable `case.json`, generated `world.sdf` and separate benchmark result folders. It refuses to reset a running Gazebo plugin. Never delete its PID file to bypass the check.

### 5.4 Run corrected RAC ON

Set source `adaptive_enabled: true`, leaving every other parameter unchanged. Repeat the Terminal A launch of Section 5.1 with the same case and robot. Verify the live parameter now reports true.

Then execute in Terminal B:

```bash
cd "$TASK"
CASE="$TASK/results/anatomy_F/uncertainty_F_D"

python3 cartesian_rectangle_benchmark.py \
  --anatomy F \
  --adaptive on \
  --world "$CASE/world.sdf" \
  --uncertainty-case "$CASE" \
  --side 0.05 \
  --side-duration 30.0 \
  --direction np \
  --reference-mode trajectory \
  --search-seeds 124 \
  --seed-step 0.3 \
  --execute --plot
```

Record the new `RESULTS` path. Both runs must complete with `PASS` for full-task work/effort comparisons. Keep any ABORT results as evidence.

To return to normal simulation, stop Gazebo, unset `SMM_UNCERTAINTY_CASE` and `SMM_UNCERTAINTY_TOOL` in the launch terminal, use the ordinary world, and omit `--uncertainty-case` from the benchmark.

## 6. Consistency checkers — required before comparison

The two checkers have different responsibilities. A matched plant alone does not imply a fair controller comparison.

Select completed run directories from the console output. For the reported historical experiment:

```bash
cd "$TASK"
OFF="$TASK/results/anatomy_F/RAC_20261228T014003_935576Z"
ON="$TASK/results/anatomy_F/RAC_20261228T141358_285067Z"
```

### 6.1 Generic N-DOF plant and forcing consistency

```bash
python3 smm_uncertainty.py verify-pair "$OFF" "$ON"
```

Expected successful output starts with:

```text
UNCERTAINTY PAIR MATCH:
```

This checks matching saved artifacts (byte hashes) for case configuration, plant manifest, nominal/perturbed robot descriptions, active joint axes/bounds, actual Gazebo link inertials and random disturbance profile. It also checks schema, runtime joint ordering/count and amplitude resolution. This checker is independent of task geometry and adaptation mode. It does **not** by itself compare controller parameters or reference trajectories.

### 6.2 Rectangle-specific RAC OFF/ON checker

```bash
python3 uncertainty_plugin/check_pair.py "$OFF" "$ON"
```

Expected successful output starts with:

```text
PAIR MATCH: same plant, profile, controller gains and screened task
```

The checker verifies:

- Same anatomy, controller plugin, reference mode, world hash and benchmark script hashes.
- Same actual Gazebo link inertia values and plant manifest, case and profile hashes, duration and random torque target file.
- Same recorded controller parameters, except `adaptive_enabled`; first run OFF, second ON.
- Same planned side lengths, side duration and transit duration as recorded by the planner, and actual screened Cartesian references: matching stages, reference times within 1e-8 s and Euclidean Cartesian reference difference at most 0.1 mm.
- Result status of both runs is reported; an ABORT is not silently converted to PASS.

The analysis script automatically invokes this checker and additionally validates runtime joint order, matching planned time grids, maximum planned joint-reference difference of 0.001 rad and, where logged, orientation-reference angle difference of 0.003 rad. It requires two successful runs with logs covering the planned task, subject to endpoint tolerances.

### 6.3 Check initial state and build provenance

Static settling under physical mismatch can produce slightly different initial actual joint states even with identical requested initial positions. Examine the exact initial configurations from the summaries, not only the spawn arguments.

```bash
python3 - "$OFF" "$ON" <<'PY'
import json, sys
from pathlib import Path
for label, folder in zip(("OFF", "ON"), sys.argv[1:]):
    d = json.loads((Path(folder) / "rectangle_summary.json").read_text())
    print(label, d["result"])
    print("  initial_q_rad:", d.get("initial_q_rad"))
    print("  initial_tcp_m:", d.get("initial_tcp_m"))
    print("  adaptive_enabled:", d["controller_parameters"]["adaptive_enabled"])
PY
```

If initial conditions or screened references differ materially, reject the pair and repeat under properly controlled conditions. Record the controller source commit/hash and local diff for each build. These checks do not prove bit-identical simulator evolution, identical run history, or statistically significant performance. The controller binary version needs separate evidence.

## 7. Generate the comparative analysis

The analysis script consumes saved run folders; Gazebo need not be running. Use the OFF run first and the ON run second. Choose a new output directory; the script deliberately refuses to overwrite an existing comparison.

```bash
cd "$TASK"

python3 compare_smm_uncertainty.py "$OFF" "$ON" \
  --out results/anatomy_F/comparison_D_corrected \
  --variation-dt 0.02
```

The default checker lives at `uncertainty_plugin/check_pair.py` relative to the analysis script. If the script is stored elsewhere (for example in Downloads), explicitly provide `--checker "$TASK/uncertainty_plugin/check_pair.py"`.

Use a **new output name** such as `comparison_D_corrected_repeat1` when re-running the analysis. Keep the variation grid the same for all comparisons, including the historical baseline. The script aligns runs by task-relative simulation time, integrates on their own recorded time grids with interpolated boundary values and excludes final settling from the planned-task metrics. There is no assumption of same row index or wall time. Total variation is calculated on the common 20 ms sampled grid, not the native controller update rate.

```bash
OUT="$TASK/results/anatomy_F/comparison_D_corrected"
cat "$OUT/comparison_metrics.csv"
cat "$OUT/joint_metrics.csv"
cat "$OUT/comparison_info.json"
```

### 7.1 Metrics and interpretation

Let T be the common analyzed task interval length, e be the logged TCP position error magnitude and j index the N active joints. The script computes time-integrated metrics using trapezoidal integration. The relevant definitions are:

```math
RMSE_{TCP}=\sqrt{\frac{1}{T}\int e(t)^2\,dt},
\qquad \tau_{RMS,j}=\sqrt{\frac{1}{T}\int\tau_j(t)^2\,dt}.
```

```math
E_{\tau}=\sum_{j=1}^{N}\int\tau_j(t)^2\,dt,
\qquad TV_j=\sum_{k=1}^{K-1}|\tau_j(t_{k+1})-\tau_j(t_k)|.
```

For commanded torque times measured joint velocity, define P_j = tau_j qdot_j. The reported work estimates are:

```math
W_j^+=\int\max(P_j,0)dt,\quad W_j^-=\int\max(-P_j,0)dt,
\quad W_j^{abs}=W_j^++W_j^-,\quad W_j^{net}=W_j^+-W_j^-.
```

Aggregate work and squared effort are sums of the individual joint metrics. Total variation is available per joint in the CSV; the sum across joints can be calculated for the all-revolute SMM. Use the same sampling grid to compare it. It measures command variation, not exclusively high-frequency oscillation. The work estimates are **not** electrical motor energy, including motor losses or regeneration; the injected disturbance is not added to the commanded torque for these metrics.

| Metric | What to evaluate |
|---|---|
| Time-weighted TCP RMSE, mean, peak error | Tracking quality in millimetres. |
| Joint RMSE and peak error | Joint tracking quality in radians. A Cartesian error and a joint-reference error measure different quantities. |
| Torque RMS, peak absolute torque | Effort and saturation-related trends by joint. |
| Squared effort [Nm²s] | Effort integral/proxy, not energy. |
| Absolute, positive, negative magnitude and net work [J] | Mechanical estimates, with the sign convention above. |
| Torque total variation [Nm] | Command smoothness on the common time grid; higher is not necessarily worse if disturbance rejection requires legitimate correction. |
| Jacobian condition | Kinematic context; does not by itself identify directional manipulability or controller deficiencies. |
| Rho and adaptive wrench | Actual reported task-space adaptation channels, not a joint torque decomposition. |

The percentage column is 100 × (ON − OFF) / |OFF|; it is blank for a near-zero denominator. A negative change in tracking error or variation corresponds to reduction. Inspect absolute differences as well as percentages.

## 8. Results and reproducibility

### 8.1 Run artifacts

Each `RIDOSC_STAR_<UTC timestamp>` directory contains the benchmark output and the saved uncertainty evidence.

| File | How to use it |
|---|---|
| `rectangle_summary.json` | Result/reason, actual controller parameters, joint ordering, model/script hashes, initial state, task plan and uncertainty metadata/timing. Review first. |
| `rectangle_plan.csv` | Offline screened reference trajectory; use for consistency checks and commanded geometry. |
| `rectangle_tracking.csv` | Recorded reference/actual TCP, joints/velocities, commanded efforts, tracking errors, condition and available adaptation diagnostics. Input to analysis. |
| `rectangle_diagnostics.jsonl` | Detailed available topic payloads and timestamps; useful for troubleshooting and separating task-space contributions. Separate topic snapshots may not be from the same C++ update. |
| Single-run plots | Review execution and safety-guard behavior. |
| `uncertainty/case.json` | Exact requested mass and disturbance settings, seeds, schema and dependency hashes. |
| `uncertainty/plant_manifest.json` | Actual sampled per-link factors, nominal synthesis and URDF hashes, ordered N joints and resolved amplitudes. |
| `uncertainty/nominal_robot.urdf` | Unperturbed expanded description. |
| `uncertainty/plant_robot.urdf` | Perturbed description sent to the simulation. |
| `uncertainty/joints.tsv` | Active joint names, child links, physical axes and disturbance bounds. |
| `uncertainty/live_link_inertia.csv` | Actual local inertial properties after Gazebo conversion/reduction. Checks realized plant equality. |
| `uncertainty/disturbance_profile.tsv` | Reproducible target knots: header gives interval, duration, knot count and DOF; then N torque targets per row. |
| `uncertainty/disturbance.csv` | Per-physics-step simulation timestamp, task-relative time and requested applied disturbance for each joint. These are Gazebo plugin requests, not measured joint torque sensors. |
| `uncertainty/arm`, `uncertainty/status` | Arming timestamp/duration and disturbance state (READY/ARMED/DONE/FAULT). |

Some diagnostic files depend on the enabled telemetry options and successful execution. A failure can leave partial files; retain these with the summary. Use elapsed simulation time, not wall time, to align logs. For a native cycle trace use the genuine controller timestamp minus `uncertainty.start_sim_s` if both refer to the same simulation clock.

### 8.2 Comparison artifacts

The comparison directory contains the following, in addition to the console summary. Plot stems are generated as both PNG and PDF.

| File | Purpose |
|---|---|
| `comparison_metrics.csv` | Full-task and per-stage tracking, effort and work metrics; OFF, ON, percentage difference. |
| `joint_metrics.csv` | N-joint tracking metrics, RMS/peak/squared effort, work and total variation. |
| `comparison_info.json` | Input run paths, joint order and N, common interval, planned joint delta, largest tracking log gaps, variation interval and interpretation notes. |
| `01_tracking.png/.pdf` | TCP error and Jacobian condition along the task. |
| `02_xy_path.png/.pdf` | Reference and executed XY rectangle; not a full 3-D pose error plot. |
| `03_torque_and_disturbance.png/.pdf` | Commanded joint efforts and corresponding actual logged injected disturbance requests. |
| `04_mechanical_work.png/.pdf` | Net commanded mechanical power and cumulative absolute work. |
| `05_joint_metrics.png/.pdf` | Per-joint RMS/peak torque, absolute work and total variation. |
| `06_adaptive_gain.png/.pdf` | Rho by available task component (if present in both runs). |
| `07_adaptive_wrench.png/.pdf` | Adaptive task-space wrench by component (if present in both runs). |
| `08_stage_rmse.png/.pdf` | Time-weighted TCP RMSE for the individual planned stages. |

Preserve original run folders and both comparison directories. Do not overwrite pre-correction results or mix CSVs from different output directories. For research provenance, archive the controller source and parameters, the anatomy/synthesis inputs, generated case and realized plant, actual random profile, and the comparison script version. Large generated run directories, archives, backups and build products should not be committed indiscriminately to Git.

### 8.3 Native-cycle diagnostics (optional further verification)

The benchmark samples topic telemetry; it does not guarantee every C++ `update()` call is recorded. To conclusively quantify zero-period events and torque closure, optional cycle-level diagnostics should record a sequence counter, actual passed period, same-cycle sliding variable, rho, adaptive wrench, exact J-transpose nominal/robust/adaptive torques, raw and final efforts. Compute:

```math
r_{ad,i}=F_{ad,i}-\rho_i\tanh(\kappa s_i),
\qquad r_{\tau}=\tau_{raw}-(\tau_{nom}+\tau_{rob}+\tau_{ad}).
```

For RAC ON with valid computation the algebraic residuals should be near numerical zero, including zero-duration cycles after correction. The difference between raw and final effort measures the net effect of post-mapping guards, not the adaptive torque. Native-cycle logging must track sequence gaps and account for observer load; ordinary ROS publisher calls are not guaranteed real-time safe. The previously supplied `rac_cycle_probe.py` is optional and requires its matching C++ instrumentation; it is not required for the ON/OFF analysis workflow here. Native-cycle confirmation is still pending for this validation, so the results below strongly support the timing diagnosis at the benchmark sampling resolution, not proof of every individual control cycle.

## 9. Demonstrated result — Anatomy F, experiment D

### 9.1 Run identities

| Mode | Run directory under `results/anatomy_F/` |
|---|---|
| Original RAC OFF | `RAC_20261228T014003_935576Z` |
| Original RAC ON (before timing correction) | `RAC_20261228T014532_541240Z` |
| Corrected RAC ON | `RAC_20261228T141358_285067Z` |

The task was a 50 mm square, 30 simulation seconds per side, 120 s planned motion, using the trajectory reference mode, with the common experiment D model uncertainty and random joint disturbance realization. The case is `uncertainty_F_D`; the archived case JSON is necessary for the complete numerical uncertainty configuration. The original and corrected pair comparison directories are `comparison_D/` and `comparison_D_corrected/`. All three executions passed.

### 9.2 Full-task metrics

| Metric | Original OFF | Original ON | Corrected ON | Corrected ON vs OFF |
|---|---:|---:|---:|---:|
| TCP RMSE [mm] | 1.337056 | 1.308996 | 1.301262 | -2.677% |
| Mean TCP error [mm] | 1.188751 | 1.166085 | 1.159796 | -2.436% |
| Peak TCP error [mm] | 2.719967 | 2.651490 | 2.634775 | -3.132% |
| Maximum joint reference error [rad] | 0.047061 | 0.046541 | 0.046284 | -1.651% |
| Integrated squared effort [Nm²s] | 419.154710 | 419.357798 | 419.436649 | +0.067% |
| Absolute mechanical work estimate [J] | 0.350040 | 0.349919 | 0.349471 | -0.163% |
| Sum of joint torque total variation [Nm] | 3.884030 | 12.928411 | 4.029500 | +3.745% |

### 9.3 Per-joint torque variation

| Joint | Original OFF [Nm] | Original ON [Nm] | Corrected ON [Nm] | Corrected ON vs OFF |
|---|---:|---:|---:|---:|
| J1 | 1.120070 | 3.611820 | 1.203114 | +7.414% |
| J2 | 1.885919 | 6.513485 | 1.925723 | +2.111% |
| J3 | 0.878041 | 2.803107 | 0.900663 | +2.576% |

Relative to original RAC ON, the corrected controller's aggregate sampled torque variation decreased by approximately 68.8%. Approximately 98.4% of the original excess variation above the OFF baseline was removed. The corrected wrench plots no longer show the prominent repeated drops to zero visible before the timing correction. The disturbance traces and Jacobian condition profiles of the corrected pair nearly overlap.

### 9.4 Stage tracking

| Side | Original OFF RMSE [mm] | Original ON RMSE [mm] | Corrected ON RMSE [mm] | Corrected ON vs OFF |
|---|---:|---:|---:|---:|
| 1 | 0.752189 | 0.741114 | 0.737862 | -1.905% |
| 2 | 1.812221 | 1.772585 | 1.761706 | -2.787% |
| 3 | 0.833586 | 0.820172 | 0.816509 | -2.049% |
| 4 | 1.614544 | 1.578145 | 1.568130 | -2.875% |

To regenerate the two historical comparisons (if their output directories do not already exist):

```bash
cd "$TASK"
OFF="$TASK/results/anatomy_F/RAC_20261228T014003_935576Z"
OLD_ON="$TASK/results/anatomy_F/RAC_20261228T014532_541240Z"
NEW_ON="$TASK/results/anatomy_F/RAC_20261228T141358_285067Z"

python3 compare_smm_uncertainty.py "$OFF" "$OLD_ON" \
  --out results/anatomy_F/comparison_D_original_recheck --variation-dt 0.02

python3 compare_smm_uncertainty.py "$OFF" "$NEW_ON" \
  --out results/anatomy_F/comparison_D_corrected_recheck --variation-dt 0.02
```

The supplied comparator is an OFF/ON ablation tool; it does not accept ON/ON as an input pair. Compare the ON columns from the two validated comparisons against the common baseline. Do not change the adaptation flags in JSON to fool the checker.

**Interpretation:** the numerical correction greatly reduced excess sampled torque variations without changing the adaptive law, deadzone or gains. Corrected adaptation delivered a modest tracking improvement over OFF, with nearly unchanged commanded mechanical work and squared effort. This is a successful 3-DOF simulation validation, not a demonstration of universal robust-adaptive superiority or guaranteed hardware stability. Additional independent disturbance seeds, uncertainty levels, anatomies and native-cycle traces are required for broader conclusions.

<!-- Optional: add links to the original and corrected plots/video here when publishing. For example, link the corrected 03_torque_and_disturbance and 07_adaptive_wrench figures to their committed image or hosted asset URLs. -->

## 10. Troubleshooting and diagnostics

| Symptom | Action |
|---|---|
| `Case has previous run artifacts; stop Gazebo and reset first` | Stop the whole launch, wait for exit, run `python3 smm_uncertainty.py reset --case "$CASE"`. Do not delete the case or regenerate D unnecessarily. |
| Reset reports recorded Gazebo PID is still alive | Resolve/stop that process before retrying; never remove its PID to bypass the guard. |
| `Case was moved`, `Plugin changed`, `Uncertainty script changed` | Restore the intended absolute case location and exact matching tool/plugin, or prepare a new case and repeat both modes. Do not edit the manifest/hash. |
| `Adaptive mode mismatch` | Check live `adaptive_enabled`, source YAML, generated YAML and sourced overlay. Respawn with the intended mode. The benchmark argument does not change it. |
| Empty status or plugin not READY | Check the launch environment variables, correct case world, shared library path, plugin dependencies and Gazebo errors. |
| Dimension or joint-name mismatch | Inspect synthesized `active_joint_names.yaml` and case joint table. One bound broadcasts, otherwise supply exactly N bounds in runtime joint order. |
| Screening failure | Review anatomy/start/reference placement, collision and joint limits. Redesign the task for both modes if needed, not just one. |
| Tracking/timing/telemetry abort | Follow the printed guard; stop/pause Gazebo. Record ABORT and reason. Do not relax guards to manufacture comparable passes. |
| Comparator reports `MISMATCH` | Check the indicated field, actual plant/profile, exact controller params and planned references. Repeat the mismatched run under the same conditions. |
| Comparator says output exists | Use a fresh output directory and retain old evidence. |
| Analysis says logs do not cover the planned task | Confirm PASS, full duration and timestamps. Do not report unequal full-task effort as an efficiency comparison. |
| Adaptive wrench still has sharp drops | Inspect `updateAdaptiveWrench()` in the actual build, verify the live parameters and synchronized native-cycle s/rho/wrench/period. Distinguish real error reversal from timing dropouts or stale telemetry. |

## 11. Research workflow and next steps

The corrected RAC implementation is the retained 3-DOF baseline. Keep its deadzone, numerical correction and gains fixed within each comparative campaign. Perform independent repetitions with both controllers under common plant and disturbance realizations, declare performance thresholds in advance, and report failed executions as outcomes. For new structures verify task definition, active joint ordering, controller dimensions, feasible screened references, orientation semantics and model consistency, not merely the successful compilation of N-DOF loops.

The next development stages comprise systematic N-DOF compatibility
assessment and validation, followed by the development of the
regressor-based robust adaptive controllers (RAC).

RIDOSC* is retained as an independent adaptive robust-gain benchmark
for comparison with the nominal robust controller (RIDOSC) and the
future regressor-based controllers (RA-IDOSC and RA-IC).