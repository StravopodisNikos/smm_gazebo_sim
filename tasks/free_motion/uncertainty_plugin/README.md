# N-DOF SMM robustness and repeatability experiments (Gazebo only)

This addition is independent of RAC/RIDOSC gains and does not change
the controller law, the synthesis YAML or the tracking/safety guards. It is
opt-in. Ordinary launch/benchmark commands work without this experiment.

## Architecture: runtime N-DOF

The reusable uncertainty and disturbance infrastructure has no fixed robot
degree-of-freedom count. It uses the ordered names from the synthesis-generated
`active_joint_names.yaml`. The expanded URDF supplies the actual joint axes,
child links and link inertials. No joint naming convention or anatomy label
is used to infer N. The supported joints are active revolute/continuous joints;
a prismatic joint would require a force injection extension.

```text
smm_synthesis
  |-- active_joint_names.yaml --> ordered N active joints
  |-- nominal YAML -----------> smm_controllers / smm_screws (unchanged)
  '-- expanded URDF ----------> uncertainty plant generator
                                  '-- perturbed URDF --> Gazebo plant
Task executor (any geometry) --> total duration + simulation start time
                                       |
Case config + seed --> N-channel profile --> Gazebo disturbance system
                                       |        (every physics step)
                                       '--> N-channel experiment log
```

All N-DOF core components are shared by 3-, 4-, 5-, 6-DOF anatomies.
The existing rectangle runner and its comparison checker are specifically
3-DOF translation benchmarks; installing this update does not implement a
6-DOF pose trajectory planner or prove 6-DOF task execution. A future
task executor supplies its duration and simulation clock to the same core.
No new uncertainty plugin or random generator is needed for additional DOFs.

## Design

The launch pipeline performs the normal synthesis, expands the URDF once,
then generates a second, "plant" robot description just before spawning.
For each URDF link with positive mass, the mass and six inertia components
are multiplied by a common scale. This is a fixed-geometry density error;
the COM, geometry, joint axes, joint limits, friction, gravity and controller
model stay as before. Random mode draws a reproducible uniform factor per
link from [1-p,1+p] (sorted by link name, Python PRNG seed). Positive mode
uses a systematic 1+p. This is **not** a percentage error in the whole
operational-space inertia matrix, nor does it test every kind of uncertainty.
The controller's nominal runtime model remains the synthesis YAML data.

A Gazebo Sim 9 world system applies an external generalized disturbance
torque at each active revolute joint. It resolves the physical parent and child links,
checks the converted joint axis, and applies an equal/opposite pure couple
along the moving world-space axis at each physics iteration. A world parent
is treated as supported by the world. The plugin never writes JointForceCmd,
never publishes controller reference commands, and never modifies ROS effort
interfaces. Its CSV records the disturbance requests applied to Gazebo
(not sensor-measured torques). The additional live-link inertia CSV records
the actual local inertials from the Gazebo entity model after fixed-link
reduction. This architecture assumes a conventional expanded URDF with
preserved active joint child frames. The plugin refuses a mismatched axis.

### Random disturbance model (V3, N-DOF)

The old geometry-specific two-pulse profile has been removed. The Python
script generates **independent random target torques** for all N active joints,
using independent per-index random streams derived from the disturbance seed. Each target is drawn uniformly from [-A_j,A_j],
where A_j is the configured maximum magnitude in Nm. The targets are
generated at equally spaced simulation-time knots (default 1 s); the
Gazebo plugin interpolates between them with a cosine easing function at
every physics step. This produces a bounded, continuously varying random
disturbance, not a periodic waveform and not independent white noise at
every physics tick. The update interval controls the temporal correlation
of the disturbance. A shorter interval produces more rapid variation.

The profile does not use task geometry, position, velocity, Jacobian,
side direction, stage, controller type, or adaptation. The benchmark gives
the total task duration and sets a common future simulation timestamp after
preflight. The plugin loads and validates the random targets before that
timestamp. It is active from the **start of execution through the entire
planned task, including approach and return if present**. It starts at
zero and fades to zero over the final update interval. No random torques
are applied during startup, planning, or final home settling after the
planned trajectory. For identical seeds and update intervals, the random
target prefix is identical for any task duration. Two different duration
runs may have different final tapers, so a paired comparison requires
matching durations. With the same index, amplitude and seed, a joint channel
retains its random sequence when N increases. This refers to channel index,
not to physical joint identity across different joint orderings.
This is a task-independent disturbance generator;
the supplied benchmark integration is still the 3R free-space rectangle.

The plugin stops if the benchmark stops renewing a 0.5 simulation-second
lease, signals stop, or the simulation clock resets. There is no hardware
use. Existing benchmark aborts still require stopping/pausing Gazebo;
these are not an emergency-stop implementation.

## 1. Install

Keep your current successful RIDOSC* gains, including the updated torque telemetry.
Only the base spawn launch and rectangle benchmark receive small,
anchor-checked inserts. Existing user edits and the RIDOSC/RIDOSC* selection are
retained. This installer supports a fresh installation or upgrade of the
previous V1 pulse or V2 random harness when its installed files match the
shipped releases. Local edits to these files are not overwritten. Stop all Gazebo
sessions first; after upgrading, create fresh schema-3 cases rather than reusing
V1/V2 cases or profiles. A failed anchor check makes no changes. Original files are saved in
a timestamped backup directory. Review with git diff. The optional helper is
installed in the source package; do not commit generated case data or builds.

Extract this archive in a local directory (example: ~/Downloads):

    cd ~/Downloads
    tar -xzf smm_uncertainty_ndof_update.tar.gz
    SIM="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim"
    python3 smm_uncertainty_ndof_update/install.py --sim "$SIM" --check
    python3 smm_uncertainty_ndof_update/install.py --sim "$SIM"
    cd "$SIM"
    git diff --stat
    git diff -- launch/spawn_smm_gazebo_control.launch.py tasks/free_motion/cartesian_rectangle_benchmark.py

Build the independent Gazebo system (uses Gazebo Ionic / gz-sim9, matching
ROS 2 Kilted). CMake requires gz-sim9 and gz-plugin3 development packages
available in the sourced ROS/Gazebo environment.

    source /opt/ros/kilted/setup.bash
    source ~/ros2_ws/install/setup.bash
    P="$SIM/tasks/free_motion/uncertainty_plugin"
    cmake -S "$P" -B "$P/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$P/build" -j2
    ls -lh "$P/build/libsmm_joint_disturbance.so"

If CMake cannot resolve the vendor packages, check your sourced environment
and send the actual configure error. Do not mix Gazebo major versions.

Reinstall the patched launch into the ROS package overlay:

    cd ~/ros2_ws
    colcon build --packages-select smm_gazebo_sim --symlink-install
    source install/setup.bash

If you modified controller defaults since the last build, include
smm_controllers in the build. Gazebo must be fully stopped before rebuilding.

## 2. Prepare a new case

First use your **known working anatomy F** synthesis inputs and successful
rectangle. Use identical input anatomy, initial configuration, gains, world
physics, timing and reference mode across the RIDOSC* ON/OFF pair.

    SIM="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim"
    cd "$SIM/tasks/free_motion"
    export SMM_UNCERTAINTY_TOOL="$PWD/smm_uncertainty.py"
    export SMM_UNCERTAINTY_CASE="$PWD/results/anatomy_F/uncertainty_F_P05_M42_D1234"
    python3 "$SMM_UNCERTAINTY_TOOL" prepare \
      --out "$SMM_UNCERTAINTY_CASE" \
      --world "$SIM/worlds/smm_empty_world_rtf075.sdf" \
      --plugin "$PWD/uncertainty_plugin/build/libsmm_joint_disturbance.so" \
      --mass-percent 5 --mass-mode random --mass-seed 42 \
      --joint-amplitudes 0.002 0.010 0.005 \
      --disturbance-seed 1234 --disturbance-update-s 1.0

The CLI amplitude order follows active_joint_names.yaml. Supply either one
value (broadcast to every active joint) or exactly N values. The actual N
and channel ordering are resolved and validated at robot spawn, after synthesis;
a vector of incorrect length is rejected. Examples independent of task geometry:

    --joint-amplitudes 0.005
    --joint-amplitudes 0.002 0.010 0.005
    --joint-amplitudes 0.002 0.010 0.005 0.005 0.005 0.005

The first form works for any supported N; the second and third require three
and six active joints respectively. These example levels are simulation
pilots, not validated universal limits.
These are amplitude bounds, not prescribed peak values or RMS values.
The mass and disturbance seeds are independent. Changing --mass-seed
does not change the random torque sequence; changing --disturbance-seed
does not change the mass/inertia factors. Changing either seed defines a
different experimental realization. No source URDF/Xacro/YAML edits are
needed when changing levels: prepare a new case and launch normally.
The launch hook automatically modifies a copy of the expanded URDF, only
for Gazebo; the controller's synthesized nominal files remain untouched.
Start gently. This example is a proposed pilot, not a validated safe
disturbance magnitude. Use a fresh case name for each different condition.
For isolated uncertainty, set --joint-amplitudes 0. For isolated
disturbances, set mass percent to zero. For a control run instrumented
identically, both must be zero. The case is created under results, not /tmp.
The source world remains untouched.

Do not edit case.json or world.sdf. The generated world embeds absolute
local paths to the plugin and case, so prepare anew if you relocate it.
Do not reset or launch two sessions sharing one case simultaneously.

### Prepare a batch of cases (optional)

You can generate many cases without changing an anatomy or editing model
files. For example, in the free_motion directory:

    for level in 0 5 10 20; do
      for seed in 1234 1235 1236; do
        python3 "$SMM_UNCERTAINTY_TOOL" prepare \
          --out "$PWD/results/anatomy_F/U${level}_D${seed}" \
          --world "$SIM/worlds/smm_empty_world_rtf075.sdf" \
          --plugin "$PWD/uncertainty_plugin/build/libsmm_joint_disturbance.so" \
          --mass-percent "$level" --mass-mode random --mass-seed 42 \
          --disturbance-seed "$seed" --disturbance-update-s 1.0 \
          --joint-amplitudes 0.002 0.010 0.005
      done
    done

These are prepared configurations, not executed runs. The plant is
generated automatically when launching each case. Select one created
directory with SMM_UNCERTAINTY_CASE before launching. Reuse it for the
paired controllers after reset. Escalate uncertainty only after reviewing
the lower-level trials; aborted runs are recorded as results.

## 3. Run RIDOSC* OFF

Set adaptive_enabled: false in your normal RIDOSC* controller configuration
and keep every other controller parameter as in your successful run.
Rebuild/re-source if needed for your install layout and respawn.

Terminal A (make sure the two exported variables from step 2 are set):

    ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py \
      controller_type:=cartesian_robust_inv_dyn_star \
      run_synthesis:=true \
      data_dir:="$HOME/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml" \
      xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
      world:="$SMM_UNCERTAINTY_CASE/world.sdf" \
      initial_joint_positions:="[0.1,0.1,-0.1]" \
      activate_controller:=true \
      start_k3d40_force_pipeline:=false \
      start_rqt_plot:=false

Wait for the usual controller startup plus SMM disturbance READY.
Inspect the runtime files:

    cat "$SMM_UNCERTAINTY_CASE/status"
    cat "$SMM_UNCERTAINTY_CASE/joints.tsv"
    cat "$SMM_UNCERTAINTY_CASE/live_link_inertia.csv"

Terminal B:

    source /opt/ros/kilted/setup.bash
    source ~/ros2_ws/install/setup.bash
    SIM="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim"
    cd "$SIM/tasks/free_motion"
    CASE="$PWD/results/anatomy_F/uncertainty_F_P05_M42_D1234"
    python3 cartesian_rectangle_benchmark.py \
      --anatomy F --adaptive off \
      --world "$CASE/world.sdf" --uncertainty-case "$CASE" \
      --side 0.05 --side-duration 30 --direction np \
      --reference-mode trajectory --search-seeds 124 --seed-step 0.3 \
      --execute --plot

The command works for RAC-only and RIDOSC-compatible benchmark versions;
on the latter you can explicitly add --controller ridosc_star.
For RIDOSC use --controller ridosc and omit --adaptive, with its matching
active plugin. For repeatability fix the task start too: when needed,
add --start-xyz X Y Z (exact numerical values from the original successful
plan, not approximate console output) to **both** runs before execution.
The original successful home-based reference can be affected by static
settling under model mismatch. Reject a pair if the plans differ materially.

Record the printed RESULTS directory. To perform preflight only omit
--execute; the plugin remains unarmed.

## 4. Run RIDOSC* ON

Ctrl-C the **entire** spawn/visualization launch and wait until Gazebo fully
exits (not simply paused). In the case-preparation terminal:

    python3 "$SMM_UNCERTAINTY_TOOL" reset --case "$SMM_UNCERTAINTY_CASE"

This archives the previous plant and disturbance session under case/history
without changing the common case configuration or world. It refuses to reset
if the recorded local Gazebo process still exists. Do not force-remove that
PID file to bypass a live-process check.

Now change **only adaptive_enabled: true**, rebuild/re-source if required,
repeat terminal A launch with the same case and start joints, and repeat
terminal B command with --adaptive on. Do not regenerate the case or modify
the source model between tests. Both runs receive the identical random mass
factors, complete random torque profile, and world file. The plugin's time
axis is aligned to the full task even if Gazebo startup times differ.

Afterward, to return to regular simulation, stop Gazebo and unset both
SMM_UNCERTAINTY_CASE and SMM_UNCERTAINTY_TOOL in the launch terminal.
Use the normal unmodified world and omit --uncertainty-case.

## 5. Results

Each benchmark RESULTS directory still contains rectangle_summary.json,
rectangle_plan.csv, rectangle_tracking.csv, existing diagnostics/torque
logs and plots. New subdirectory uncertainty/:

| File | Meaning |
|---|---|
| case.json | Configured mass uncertainty, mass seed, disturbance seed, torque bounds, update interval, hashes of script/plugin/world |
| plant_manifest.json | Nominal and perturbed URDF hashes, actual simulated mass factors, nominal synthesis file hashes, DOF, ordered names and resolved amplitude bounds |
| nominal_robot.urdf | Expanded URDF before perturbation |
| plant_robot.urdf | Expanded URDF sent to RSP/Gazebo spawn |
| joints.tsv | Active joint names, child names, unit joint axes and disturbance bound |
| live_link_inertia.csv | Gazebo local mass/inertia values after URDF-to-SDF conversion |
| disturbance_profile.tsv | Random torque targets: first line update interval, task duration, knot count, DOF; following rows J1...JN [Nm] at successive time knots starting at 0 s |
| arm | Simulation-time start and duration of the entire task |
| disturbance.csv | Per-physics-step simulation timestamp, task time, applied requested disturbance torque for each joint |
| status | READY/ARMED/DONE or FAULT from the world system |

The summary records the case ID, profile hash, task duration and task clock.
Align the disturbance data by task time and the controller cycle log by its
genuine simulation stamp minus start_sim_s. Benchmark elapsed_sim_s is
already relative to task start; no approach offset is needed. Do not assume
row indices are synchronized. Do not add disturbances to the commanded
torques when calculating commanded mechanical work, and do not call the
mechanical work an electrical-energy measurement.

Use the included consistency checker for a completed pair:

    python3 "$SIM/tasks/free_motion/uncertainty_plugin/check_pair.py" \
      /absolute/path/to/OFF_RESULTS /absolute/path/to/ON_RESULTS

This checks matching model hashes and actual Gazebo inertials, case, anatomy,
controller gains (except adaptive_enabled), reference mode, actual random profile, screened full task
and duration. Initial conditions should also be checked in both summaries.
An aborted run is an experimental result, not a reason to increase guards.
If planning/initialization fails, report that separately from a tracking abort.
Compare full-stroke effort/work only for completed equal-duration runs;
compare common-time intervals plus completion for aborted cases.

## 6. Generic N-DOF integration

Use the same preparation command with a broadcast amplitude, or specify an
N-element amplitude vector. For example, for a 6-DOF synthesis use

    xacro_path:=urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro

in the ordinary launch command and supply six valid initial joint positions
for that anatomy (not the 3-DOF example above). Runtime synthesis must
produce the six active names and matching model. The same setup works for
4- and 5-DOF models once their respective structure and Xacro are available.

For integration with a future task runner, use the same Python module:
`Experiment(case, world, data_dir, live_urdf_xml, active_joint_names, result_dir)`.
Wait for `ready()`, run normal task preflight, call `prepare_profile(total_duration)`,
choose a common future simulation timestamp, call
`arm(current_sim_time, start_sim_time, total_duration)`, wait for ARMED
before task start, and call `tick(current_sim_time)` during execution.
Use `finish()` once the task and disturbance interval complete, then
`close()` in a finally block to stop the disturbance and archive evidence.
Use the existing rectangle adapter as a reference for the synchronization
and watchdog sequence. These calls take no geometry, joint angles or IK input.
The task runner must separately maintain its own trajectory, safety and
telemetry guards. The preparation/spawn hook is also installable without
the rectangle adapter:

    python3 smm_uncertainty_ndof_update/install.py --sim "$SIM" --core-only

For non-rectangle experiments the reusable artifact consistency check is:

    python3 "$SMM_UNCERTAINTY_TOOL" verify-pair \
      /absolute/path/to/OFF_RESULTS /absolute/path/to/ON_RESULTS

It compares experiment realization and resolved active joint ordering, but
does not check task reference or controller gains. Each new task runner
must additionally check those for a paired controller comparison.

## 7. Proposed experimental design (fixed tuning)

Use each case for BOTH RIDOSC* OFF / ON and repeat for each selected anatomy.
The following examples are for the existing 3-DOF pilot, not universal acceptable levels:

| Condition | Mass percent | Joint disturbance amplitudes (Nm) |
|---|---:|---|
| Baseline | 0 | 0, 0, 0 |
| Mass-only pilot | 5 | 0, 0, 0 |
| Disturbance-only pilot | 0 | 0.002, 0.010, 0.005 |
| Combined low | 5 | 0.002, 0.010, 0.005 |
| Combined medium | 10 | 0.004, 0.020, 0.010 |

Use several predeclared mass/disturbance seed pairs, e.g. (42,1234),
(43,1235), (44,1236), and a systematic +mass case
to complement random errors. Stop escalation if guards fail. A different
anatomy may have a different feasible task region: for controller comparison
within an anatomy match path and timing; for cross-anatomy comparison document
whether the task is identical or anatomy-specific. No retuning between cases.

Compare completion rate, peak/RMS TCP error, peak joint error, settling,
tracking error throughout random forcing, command RMS and peak torque, duty of
limiting, mechanical work, nominal/robust/adaptive cycle-wise torque and
torque variation. Report uncertainty levels where adaptation actually helps
and where it increases ripple without material improvement.

## Validation and limitations

Offline test: python3 test_offline.py (in the extracted archive), requires
PyYAML. This tests deterministic perturbation, physically consistent mass
and inertia scaling, unchanged nominal files, random-seed independence, amplitude bounds,
handshake, log validation and reuse with synthetic telemetry. It tests
3, 4, 5, 6 and 9 joint models, including broadcast amplitudes, exact N-element
vectors, incorrect length rejection and stable random stream prefixes.
Run the standalone C++ sampler test (no Gazebo headers needed):

    g++ -std=c++17 -Wall -Wextra -pedantic test_profile.cpp -o test_profile
    ./test_profile

The standalone N-DOF C++ profile sampler was compiled and compared
numerically with the Python generator on multiple intervals and durations. Installer anchors were tested on the RAC
trajectory and RIDOSC comparison sources. Gazebo Sim 9/ROS Kilted were not
available on the development machine, so C++ native compilation, axis
resolution, real-time scheduling and actual live physics response still need
the first local smoke test. Use an all-zero instrumented case first if desired.
The plugin observes per-link inertials, not ground-truth torque sensors.
