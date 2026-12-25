# M11 — one-call anatomy preparation and massage task

Install after the existing M09 v4, M10 demo, and surface feasibility scanner.
Extract the archive into the root of `smm_gazebo_sim` and rebuild that package
once so its existing `install(DIRECTORY launch ...)` installs the new launch.
No existing controller/synthesis/metrics C++ code or launch is replaced.

## New anatomy

1. Stop other Gazebo, RViz, synthesis and joint-state publishers.
2. Edit the **source** `smm_synthesis` assembly/configuration templates. If your
   installation is not symlinked, rebuild `smm_synthesis` to install the change.
3. Run this from a sourced ROS 2 workspace:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  anatomy:=B run_synthesis:=true \
  ik_seed:='[0.33886838,0.34128748,-1.4]' \
  normal_force:=2.0 stroke_duration:=20.0 execute_task:=false
```

The `ik_seed` is the useful seed for the user's previously tested anatomy B;
for new anatomies it is optional. `run_synthesis:=true` is the default. It runs
existing `master_synthesis_ndof.launch.py headless:=true` and checks that the
expected extractor YAMLs were freshly written. If you have already generated
and checked your new synthesis with the visualization launch, stop it and use
`run_synthesis:=false`. No manual edits to generated `smm_data` files.

The preparation child uses the existing installed controller generator and
same installed Xacro path/arguments as the Gazebo spawn launch. It checks the
expanded `SMMGazeboSystem` and initial positions, copies audit snapshots of the
synthesis outputs, generates a reference surface path from the selected world,
searches (in adaptive mode), runs dense contact planning and approach screening,
and generates a fresh compliant SDF/manifest beside the planning SDF. No Gazebo
or task publisher is started by the preparation child. A nonzero child exit or
non-PASS receipt shuts down the top-level launch. Only a verified PASS starts
M10, which re-expands the same Gazebo configuration and verifies the live URDF,
all existing safety guards, force-regulation corridor and metric startup gate.

`path_mode:=adaptive` (default) tries the original local stroke first, then
nearby translated paths with the same projected length. It does NOT silently
shorten the stroke. If the scan fails, choose an anatomy, seed, grid or explicitly
set `stroke_scale:=0.5`; any change in trajectory must be disclosed in the
experiment. `path_mode:=fixed` forbids relocation. Geometry parameters:
`x0:=-0.18 y0:=0.055 y_end:=0.09 stroke:=0.09`; units metres. A different
`planning_sdf` regenerates geometry from that world using these local coordinates.
The planner remains restricted to 3 DOF and the existing certified ellipsoid
scene/tool; it does not automatically make arbitrary worlds or anatomies feasible.
`home_q:='[0.0,0.0,-0.6]'` is also screened, not assumed collision-free.
The controller gains and compliant model defaults are not changed.

## Run after passing preflight, without repeating offline preparation

The launch prints `M11 PREPARE_PASS` and the absolute preparation directory.
After M09 `PREFLIGHT_PASS`, close the launch with Ctrl+C. Copy that printed path:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  prepared_dir:=/absolute/path/to/printed/prepared_directory \
  normal_force:=2.0 stroke_duration:=20.0 execute_task:=true
```

Repeat with 5 N and 20 or 10 s after successful 2 N. Explicit `prepared_dir`
reuses existing geometry/model/world and bypasses synthesis/prepare, regardless
of the `run_synthesis` flag. Current synthesis and preparation input hashes must
still match; if an anatomy changed, omit `prepared_dir` and prepare anew. The
preflight and full normal-reference corridor run on every M10 execution, even
when preparation is reused. Execution outputs always use fresh subdirectories.
`prepare_only:=true` with `execute_task:=false` stops after offline preparation
without starting Gazebo/RViz. Live preflight is the default (no targets sent).

The user may change the controller defaults path via `controller_defaults_yaml`,
but the underlying M09 still requires the validated RIC-R6 parameters. The
compliant contact plugin must already be compiled. This is a simulation benchmark,
not certified human-contact control.

## Files and validation

One preparation folder per new attempt is stored under `results/anatomy_<label>`
with the model, reference and selected geometry, contact/approach plans, copied
synthesis YAMLs, `preparation.json`, and subsequent per-run logs. The unique
runtime SDF and manifest are written beside the planning SDF; existing worlds
and old experiments are not overwritten. If the master synthesis in your local
version intentionally omits an extractor output, the freshness gate fails closed;
check the extractors instead of bypassing it for unverified data.

Locally checked: Python syntax; end-to-end fixed-path preparation using the old
anatomy A fixture and real offline geometry/contact/approach/world planners, with
mocked ROS synthesis, controller generator, Xacro and plugin; reuse PASS and
rejection after a changed synthesis YAML. ROS 2 / Gazebo were not installed in the
assistant environment, so actual node startup and anatomy B need user-side testing.
