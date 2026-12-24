# M09 v4: compliant phantom (Gazebo Sim 9 / ROS 2 Kilted)
Simulation only. This is a reduced-order normal compliance model, not FEM/deformable visual geometry, a human tissue model, or a clinical force limit.

## Install / build

Extract the ZIP contents into:
`~/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/tasks/massage`.
Existing M04/M06/M08 scripts remain required and are unchanged. Keep v3 for comparison; v4 is a new script.

```bash
cd ~/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim/tasks/massage
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash
cmake -S compliant_contact -B compliant_contact/build -DCMAKE_BUILD_TYPE=Release
cmake --build compliant_contact/build -j2
ctest --test-dir compliant_contact/build --output-on-failure
```

This standalone shared library is not a new ROS package and does not require colcon.
CMake needs the Gazebo Sim 9 development CMake packages (ROS vendor or matching Ionic SDK). Do not install a different Gazebo major version to fix a missing package. Send the CMake error if configuration fails.

## Generate a NEW runtime world

```bash
python3 massage_compliant_world.py \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --urdf results/model/robot.urdf \
  --plugin compliant_contact/build/libsmm_compliant_contact.so \
  --out-sdf ../../worlds/smm_interaction_massage_compliant.sdf \
  --stiffness 5000 --damping 30 --friction 0.30
```

The original world and mesh are not modified; they are still used by M09 for conservative screening. Only the phantom collision and its now-inapplicable contact/touch sensor/system are removed in the runtime world. The ellipsoid visual and all other models' collisions remain. Physics uses 1 ms and RTF 1, retaining the original physics detector configuration. The manifest binds the planning source, URDF, runtime SDF, plugin binary and config. To change physical parameters or rebuild the library, use a fresh runtime world/manifest filename and restart Gazebo. The phantom is no longer a physical obstacle to other robot links; the original screened virtual ellipsoid is retained as a **software** exclusion for those links.

## Launch Gazebo

Stop previous simulation and publishers. In a sourced terminal:

```bash
PKG=$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PKG/tasks/massage/compliant_contact/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  controller_type:=cartesian_robust_impedance \
  run_synthesis:=false \
  data_dir:="$HOME/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml" \
  xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
  world:="$PKG/worlds/smm_interaction_massage_compliant.sdf" \
  initial_joint_positions:="[0.0,0.0,-0.6]" \
  activate_controller:=true \
  start_k3d40_force_pipeline:=true \
  k3d40_force_sign:=1.0 \
  k3d40_raw_to_sensor_matrix:=1,0,0,0,0,1,0,-1,0 \
  start_rqt_plot:=false
```

Preserve RIC-R6 parameters: k1=20, k2=5, lambda=15, mass=2.5, damping=120, stiffness=1600, use_external_wrench=false. The outer loop uses the measured force and changes Cartesian position; no fake force message is published to the controller.

In another terminal:
```bash
gz topic -e -t /massage/compliant_status
# Expect data: "<configuration ID from generator> READY"
# Ctrl+C
gz topic -e -t /massage/compliant_contact
# At home Fn_N=0, indentation_m=0; Ctrl+C
ros2 param get /controller_manager update_rate
```

The old `/massage/contact` is intentionally no longer the interaction diagnostic. Model force is applied to massage_tool at the sphere contact point every physics step, not to the world/TCP marker and not directly to the controller. The real simulated K3D40 joint wrench and its existing compensation/transform pipeline should respond to it. `/massage/compliant_contact` contains JSON strings with sim time, actual indentation, Fn, Ft, normal, force vector and point. Contact samples are emitted every physics step; off-contact samples at 100 Hz.

## Plan choice / execute

Set PLAN to the directory from your most recent PASS that corresponds to the current ORIGINAL mesh SDF (not the generated compliant SDF). If you are not sure, list compatible directories in tasks/massage:

```bash
python3 - <<'PY'
import hashlib,json
from pathlib import Path
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
s=sha("../../worlds/smm_interaction_massage_mesh.sdf")
u=sha("results/model/robot.urdf")
for p in Path("results").glob("*/approach_plan.json"):
    j=json.loads(p.read_text())
    hashes=j.get("input_sha256",{}).values()
    if j.get("result")=="PASS" and s in hashes and u in hashes:
        print(p.parent)
PY
```

Select the same stroke/home geometry as your last mesh test. The complete input fingerprints are checked again by M09; if any mismatch, re-run the existing `massage_approach_plan.py` with the original mesh SDF and prior M04 input paths. Do not edit the hashes or feed the compliant world to the planner.

```bash
PLAN=results/approach_plan_mesh  # REPLACE if your matching PASS is named differently
python3 massage_trajectory_force_regulator_v4.py \
  --plan-dir "$PLAN" \
  --urdf results/model/robot.urdf \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --runtime-manifest ../../worlds/smm_interaction_massage_compliant.manifest.json \
  --normal-force 2.0 --tangential-force-limit 10.0 \
  --normal-peak-headroom 3.5 --stroke-duration 20.0 \
  --recovery-timeout 5.0 --out results/m09_v4_compliant_2N_20s \
  --execute --plot
```

The script performs the full offline corridor checks and verifies the expected plugin heartbeat before its normal M09 live preflight. Omit --execute for live preflight only; --offline-only uses no Gazebo/ROS. Use a fresh output directory each time. If the nominal 20 s test completes and force data are satisfactory, test 2 N/10 s, then 5 N/20 s, 5 N/10 s, and finally 5 s if all sampled guards pass. The adaptive supervisor can extend nominal stroke duration. Hard guards still abort immediately. On ABORT, pause/stop Gazebo: the controller can retain the final reference. Do not resume a faulted simulation.

## Log in separate terminals before starting M09

```bash
gz topic -e -t /massage/compliant_contact > compliant_contact_2N.log
gz topic -e -t /smm/k3d40_force_sensor_sim/raw_wrench > raw_wrench_compliant_2N.log
ros2 topic echo /smm_cartesian_controller/external_wrench > ros_wrench_compliant_2N.log
```
The three commands are separate terminals. Stop each with Ctrl+C after run. Send logs, summary, tracking CSV and plots. Compare applied Fn vs measured normal force with timestamps: the analytic model's ground truth is diagnostic only, never feedback for M09.

## Model / limits

Exact nearest ellipsoid point for a sphere center outside the ellipsoid; indentation = radius minus the closest distance (clamped at zero). The outward normal is the normalized center-to-surface separation vector from surface toward center. Normal force is max(0, k*indentation+b*(1-exp(-indentation/0.0002))*indentation_rate). Smooth Coulomb-like sliding friction uses actual contact point velocity and regularization 0.002 m/s. No static-friction state, no material hysteresis, no spatially varying stiffness, no distributed pressure, no coupled human motion. Initial trial values are not identified tissue properties.

If model depth >3 mm, force magnitude >20 N, sphere center goes inside ellipsoid, model disappears, or configuration is invalid, plugin requests a latched Gazebo pause; force is not silently clipped. These are validity limits, NOT the M09 force thresholds. The M09 normal peak guard is min(target+headroom,7.5 N) during the stroke; headroom 1.5..3.5 N. Stationary limit remains target+1.5 N, tangent guard max 10 N, recovery remains bounded. M09 uses sampled measured force at 50 Hz; it is not an emergency stop, and faster peaks may be missed. The 1 kHz diagnostic should be reviewed independently.

## Verification performed
Standalone C++ contact math compiled and tested: 2 N and 5 N static equilibria, off-contact, normal damping, no attraction, oblique projection and friction. Python scripts compile. World generator and manifest verified on the existing offline fixture (with a dummy binary purely for generation testing); table/ground unchanged. Force-limit boundary tests passed. M09 offline fixture screening passed (12,403 corridor checks, max condition 5.683). Gazebo SDK and ROS runtime are not installed in the authoring environment, so actual plugin compilation/loading, live F/T transmission and full trajectory remain to be verified on your PC.
