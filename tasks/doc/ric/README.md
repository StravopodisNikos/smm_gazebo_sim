# RIC-R6 — SMM compliant massage task

**Package:** `smm_gazebo_sim`  
**Controller:** `smm_controllers/CartesianRobustImpedanceController`  
**Controller instance:** `smm_cartesian_controller`  
**Main launch:** `smm_massage_anatomy.launch.py`

This guide documents the current 3-DOF Serial Metamorphic Manipulator (SMM)
simulation workflow for testing robust Cartesian impedance control across
different anatomies without manually retuning the controller.

The task combines tangential Cartesian position tracking and closed-loop
normal-force regulation against a simulated compliant ellipsoid. The
environment applies contact forces to the tool; a simulated K3D40
force/torque sensor measures the transmitted loads. A sensor processing
node compensates payload gravity and transforms the measured force into
world coordinates. An outer force regulator adjusts the Cartesian
reference followed by the inner RIC-R6 controller.

> Simulation benchmark only. The compliant environment is a reduced-order
> contact model, not a validated human tissue model. The current task
> does not validate physical human-contact operation.

## 1. Prerequisites

The existing SMM synthesis, screw theory, controllers, Gazebo simulation,
metrics and visualization packages must be built and sourced. The M09
compliant contact plugin, M10 demo, M11 anatomy preparation and M12
gravity compensation updates must already be installed.

In a new terminal:

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
source install/setup.bash
```

The current workflow uses the 3-DOF Xacro:

```text
smm_synthesis/urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro
```

The planning world is `worlds/smm_interaction_massage_mesh.sdf`. Preparation
generates a matching compliant runtime world and manifest automatically.

Change anatomy parameters **only in the source configuration of
smm_synthesis**. Do not manually modify `smm_data/synthesis/yaml`, which
contains automatically generated model data.

## 2. Run a new anatomy automatically

After editing the appropriate synthesis source YAML, run:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  anatomy:=C \
  run_synthesis:=true \
  path_mode:=adaptive \
  normal_force:=2.0 \
  stroke_duration:=20.0 \
  execute_task:=true
```

The launch performs synthesis, generates the robot description and control
configuration, searches for an IK-feasible task region, screens the
trajectory and collisions, generates the compliant runtime world, starts
Gazebo and RViz, starts the controller and measurement/metric nodes, and
executes the task after the required preflight checks.

The `anatomy` argument is an **experiment label**, not a selector for a
specific synthesis configuration. The actual anatomy comes from the
synthesis inputs.

If preparation fails, Gazebo is not started. A preparation PASS does not
by itself certify controller performance; runtime checks remain active.

## 3. Task-placement and initial-configuration arguments

Different anatomies can have different reachable and well-conditioned
workspace regions. The following arguments adapt the task without
changing the RIC gains.

| Argument | Meaning | Default |
| --- | --- | --- |
| `anatomy` | Output label, e.g. A, B, C | B |
| `run_synthesis` | Regenerate anatomy/model data from source parameters | true |
| `path_mode` | `adaptive`: search surface offsets; `fixed`: use specified path | adaptive |
| `home_q` | Initial and final active-joint positions, rad | `[0.0,0.0,-0.6]` |
| `ik_seed` | Initial joint-space seed for IK, rad | `[0.0,0.0,-0.6]` |
| `x0` | Ellipsoid-local starting X, m | -0.18 |
| `y0` | Ellipsoid-local starting Y, m | 0.055 |
| `y_end` | Ellipsoid-local ending Y before scaling, m | 0.09 |
| `stroke` | Positive magnitude of travel toward negative local X, m | 0.09 |
| `stroke_scale` | Scale of both in-plane displacements, (0, 1] | 1.0 |
| `grid_mm` | Adaptive surface-search grid spacing, mm | 20 |
| `search_radius_mm` | Adaptive search radius around nominal start, mm | 160 |
| `seed_count` | Number of IK seeds in adaptive search (2–29) | 4 |
| `normal_force` | Desired outward normal force, N (1–5) | 2.0 |
| `stroke_duration` | Nominal executed stroke duration, simulation seconds (5–30) | 20.0 |
| `prepare_only` | Offline preparation without spawning Gazebo | false |
| `execute_task` | Enable actual simulated task execution | false |
| `prepared_dir` | Reuse an existing successful preparation | empty |

For a fixed path with scale one, the end position in ellipsoid-local XY is
`[x0 - stroke, y_end]`. The Z coordinate and outward normal are calculated
from the ellipsoid; the tool center is offset along that normal. The
specified stroke is not the surface arc length.

The active-joint order for the current 3-DOF model is:

1. `base_plate__base_link`
2. `active_module_a_1__active_module_b_1`
3. `active_module_a_2__active_module_b_2`

Confirm this order for a new structure. The launch and planner validate
the current generated names.

`home_q` changes the simulation start/return configuration, while
`ik_seed` guides the numerical IK search. They do **not** change the
pseudojoint anatomy. A seed is not a guaranteed IK solution.

To list all current launch arguments:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py --show-args
```

## 4. Search a larger task region

If the default surface region is not reachable, retain the current
anatomy and broaden the offline search. Use `run_synthesis:=false` only
when the generated model data already match the desired source
configuration.

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  anatomy:=C \
  run_synthesis:=false \
  path_mode:=adaptive \
  search_radius_mm:=520 \
  grid_mm:=20 \
  seed_count:=12 \
  stroke_scale:=0.5 \
  normal_force:=2.0 \
  stroke_duration:=20.0 \
  prepare_only:=true
```

This is a diagnostic search over a larger surface region with a shorter
stroke and more IK seeds. It may take longer and does not guarantee
feasibility. It preserves the joint, conditioning and collision guards.

A `SCAN_PASS` is only a coarse IK result. Use the resulting
`geometry/surface_scan.json` and `contact_plan/contact_plan.json` to
identify the selected local start/end and the initial hover IK solution.
The dense contact plan and full approach/return screening must also pass.

## 5. Manually guide a new task (Anatomy C example)

In the Anatomy C trial, the wider surface search found a feasible shorter
stroke. The original home-to-hover and return paths failed the Jacobian
conditioning check, although hover, descent and contact geometry passed.
We selected the screened initial hover configuration as the new home to
avoid that poorly conditioned transfer.

For **this exact synthesized Anatomy C**, use:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  anatomy:=C \
  run_synthesis:=false \
  home_q:='[1.3476331520190779,-1.289302908685031,1.3738815383720107]' \
  ik_seed:='[1.3476331520190779,-1.289302908685031,1.3738815383720107]' \
  path_mode:=fixed \
  x0:=-0.12 \
  y0:=0.075 \
  y_end:=0.0925 \
  stroke:=0.045 \
  stroke_scale:=1.0 \
  normal_force:=2.0 \
  stroke_duration:=20.0 \
  execute_task:=true
```

The fixed local path runs from (-0.12, 0.075) m to
(-0.165, 0.0925) m. The initial hover clearance is 20 mm. This example
keeps the existing RIC gains, uses a home at the initial hover, and
does not validate the original long approach/return to [0, 0, -0.6] rad.

**Status at documentation time:** the revised Anatomy C launch has
successfully spawned Gazebo; completion of its contact stroke is pending.
These coordinates and joint angles are not transferable guarantees for
other anatomies. Obtain their own screened IK solutions and re-run
preparation.

## 6. Prepare once, execute repeatedly

For a new anatomy, run the desired preparation command with
`prepare_only:=true` instead of `execute_task:=true`. Wait for
`M11 PREPARE_PASS`. Save the exact preparation directory printed by
the launch:

```bash
PREP="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/tasks/massage/results/anatomy_C/prepared_<timestamp>"
```

Replace the placeholder with the successful preparation's actual timestamp.

Execute it without regenerating the anatomy or offline plan:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  prepared_dir:="$PREP" \
  normal_force:=2.0 \
  stroke_duration:=20.0 \
  execute_task:=true
```

A different force target and duration can be requested for the same
geometry, subject to all preflight, corridor, force and velocity guards:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  prepared_dir:="$PREP" \
  normal_force:=5.0 \
  stroke_duration:=10.0 \
  execute_task:=true
```

Stop the previous simulation if it is still running. Reuse verifies the
saved preparation and input fingerprints. If synthesis inputs changed,
create a fresh preparation rather than overriding failed checks.

## 7. Controller and environment settings

The existing RIC-R6 reference configuration for the 3-DOF experiment is:

| Parameter | Value per position axis |
| --- | --- |
| `impedance_mass_position` | 2.5 |
| `impedance_damping_position` | 120 |
| `impedance_stiffness_position` | 1600 |
| `lambda_position` | 15 |
| `k1_position` | 20 |
| `k2_position` | 5 |
| `use_external_wrench` | false |
| `desired_wrench_position` | 0 |

Default contact stiffness is 5000 N/m, damping 30 Ns/m and friction
coefficient 0.30. The current benchmark uses 1 ms physics, 1000 Hz
controller update, 100 Hz configured simulated F/T sensor and 50 Hz
outer task execution. Asynchronous received measurement rates may be
lower than the configured sensor rate.

The measured external force is used by the outer reference regulator,
not directly by the internal RIC wrench-feedback term in this benchmark.
Changing `use_external_wrench` would change the control architecture;
the current M09 preflight requires it to remain false. Adaptive normal
reference gain and adaptive path timing are not the thesis RAIC
controller.

## 8. Troubleshooting and diagnostics

| Output / reason | Interpretation and action |
| --- | --- |
| `SCAN_FAIL` | No coarse IK-feasible candidate found; search a larger region, use more seeds or shorten/relocate the stroke. |
| `different_TCP_determinant_branch` | Selected IK branch differs from home; select a screened home/seed or different path. |
| `jacobian_condition` | A sampled Jacobian exceeds the configured condition threshold. Change the transfer or task geometry, not the guard. |
| `collision_or_clearance` | Required link clearance could not be certified, or an intersection was confirmed. Relocate the task/configuration. |
| `PREPARE_FAIL` | Offline screening failed; no Gazebo task is started. |
| Runtime `ABORT` | No further targets are published. Stop/pause Gazebo as needed; the effort controller may hold its last target. |

Useful checks in additional sourced terminals:

```bash
ros2 control list_controllers
ros2 param get /controller_manager update_rate
ros2 param get /smm_cartesian_controller use_external_wrench
ros2 topic echo /smm_cartesian_controller/jacobian_condition --once
```

Compare the modeled contact force, simulated sensor output and
gravity-compensated measurement in separate terminals:

```bash
gz topic -e -t /massage/compliant_contact
```

```bash
ros2 topic echo /smm/k3d40_force_sensor_sim/raw_wrench
```

```bash
ros2 topic echo /smm_cartesian_controller/external_wrench
```

M12 startup should report a payload-model PASS and stationary tare PASS.
The force signals are not identical quantities; compare them in matching
frames with aligned simulation timestamps.

## 9. Results and reproducibility

Each automatic preparation and execution has a unique UTC timestamp:

```text
tasks/massage/results/anatomy_C/
  prepared_<UTC timestamp>/
    model/
    synthesis_snapshot/
    geometry/
    contact_plan/
    approach_plan/
    preparation.json
    execute_2N_20s_<UTC timestamp>/
      live_robot.urdf
      m09_summary.json
      m09_tracking.csv
      m09_trajectory_force.png
      m09_stroke_tracking.png
      m10_demo.rviz
      m10_inputs.json
      m10_manipulability.csv
```

`preparation.json` is written on successful preparation; incomplete or
failed directories may lack it. Files inside each execution directory
retain stable names: the directory identifies the individual run.
Synthesis snapshots and input hashes provide useful provenance.
A complete raw sensor/contact telemetry archive, calibration record and
Git revision snapshot are still recommended additions.

Find and open the latest execution for an anatomy (not necessarily a PASS):

```bash
cd ~/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/tasks/massage

RUN=$(python3 - <<'PY'
from pathlib import Path
runs = list(Path("results/anatomy_C").glob("prepared_*/execute_*"))
if not runs:
    raise SystemExit("No execution directories found")
print(max(runs, key=lambda p: p.name.rsplit("_", 2)[-2:]).resolve())
PY
)

if [ -n "$RUN" ]; then
  echo "$RUN"
  ls -lh "$RUN"
  python3 -m json.tool "$RUN/m09_summary.json"
  xdg-open "$RUN"
fi
```

The summary reports PASS/FAIL, force metrics, tracking errors, recovery
events and controller parameters. The tracking CSV contains measured
force and motion data, including baseline correction; it is not an
archive of all raw K3D40 samples. The manipulability CSV records the
real-time kinematic and dynamic metrics.

For scientific comparisons across anatomies, keep controller parameters
fixed and record the actual task geometry, home configuration, force
reference, stroke duration and environmental parameters. Report common-path
experiments separately from morphology-specific paths, and distinguish
offline geometric infeasibility from online controller performance.

The detailed RIC mathematical derivation will be documented separately
after validation of the implementation.
