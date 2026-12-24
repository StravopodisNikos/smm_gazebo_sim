# M07 — explicit ellipsoid collision mesh for the SMM world

Purpose: eliminate unknown ellipsoid tessellation as a variable in the NO_CONTACT test. This is a geometry diagnostic, not yet a demonstrated physics fix. No changes to RIC-R6, URDF, robot inertia, gains, synthesis, home, contact floor, or timestep. The original source world and existing plans remain unchanged.

## Install on the ROS 2 PC

Unzip this archive under `smm_gazebo_sim/tasks/massage`, then run from that task directory:

```bash
python3 m07_mesh_update/install_massage_mesh_support.py --task-dir .
```

The installer checks the expected code blocks in the previously supplied M04/M06 scripts before editing, backs up the original files, and installs the helper `massage_ellipsoid_mesh.py`. If the anchors differ, it stops without changes; send the error and local script for review. The M07 executor itself is unchanged.

## Generate a variant of the real world (not a standalone probe)

```bash
python3 massage_ellipsoid_mesh.py \
  --sdf ../../worlds/smm_interaction_massage_test.sdf \
  --out-sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --mesh ../../worlds/meshes/massage_ellipsoid_collision.stl
```

The helper preserves the world name, visual ellipsoid, position, table, models, contact sensor, plugins, and physics selection. Only `human_back_target/back_surface` collision geometry is replaced. It writes binary STL in metres and a JSON certificate. It refuses to overwrite an existing output SDF or mesh. The URI is an absolute `file://` URI to the generated STL, so generate it on the target PC; regenerate when moving the workspace. The conservative envelope is the original ellipsoid, not a larger collision proxy. The verifier checks the actual float32 mesh for containment, closed convex hull surface, outward winding and a global error bound <=0.1 mm. Offline screening hashes both SDF and STL; the executor requires that mesh fingerprint and revalidates the envelope.

## Screen without regenerating synthesis or contact IK

Run in the massage task directory. Reuse the geometry/contact planner inputs from the last successful screening report:

```bash
plan_input() {
  python3 -c '
import json,sys
from pathlib import Path
r=json.load(open("results/approach_plan_contact_debug_2/approach_plan.json"))
paths=[p for p in r["input_sha256"] if Path(p).name==sys.argv[1]]
assert len(paths)==1, paths
print(paths[0])' "$1"
}
python3 massage_approach_plan.py \
  --urdf results/model/robot.urdf \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --geometry "$(plan_input geometry.json)" \
  --contact-plan "$(plan_input contact_plan.json)" \
  --hover "$(plan_input hover.csv)" \
  --descent "$(plan_input descent.csv)" \
  --contact "$(plan_input contact.csv)" \
  --home-q 0 0 -0.6 --approach-duration 20 --return-duration 20 --hz 100 \
  --out results/approach_plan_mesh --plot
```

Use the actual last PASS report directory if it is named differently. Require overall PASS. Next, run M07 offline-only:

```bash
python3 massage_first_contact.py --plan-dir results/approach_plan_mesh \
  --urdf results/model/robot.urdf \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --out results/m07_mesh_offline --offline-only
```

## Run the actual SMM simulation

Restart the normal SMM launch with all prior arguments/gains/initial positions unchanged, but set world to the source file by absolute path:

```bash
world:="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/worlds/smm_interaction_massage_mesh.sdf"
```

This is a launch argument, not a separate shell command. No rebuild needed when the launch resolves an absolute path. Retain the current collision detector initially to isolate this single variable. Do not start a second world simultaneously. Check simulator log for mesh load warnings; check collision overlay, `/massage/contact`, and K3D40 feedback.

Once live preflight succeeds, execute:

```bash
python3 massage_first_contact.py --plan-dir results/approach_plan_mesh \
  --urdf results/model/robot.urdf \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --out results/m07_mesh_contact --execute --plot
```

In another terminal `gz topic -e -t /massage/contact` should report contact if generated. Also monitor raw and processed K3D40. No increase to the penetration-search floor. If still NO_CONTACT, do not advance to force regulation; verify mesh load and collision filtering/actual Gazebo physics. This update was developed and validated offline only; it is not a Gazebo runtime validation or a safety certification.

## Rollback

Stop Gazebo, use the original SDF in the launch, and use the original corresponding screened plan. Restore the backed-up Python scripts if desired. The updated scripts retain native ellipsoid support as well. Do not edit plan hashes manually.
