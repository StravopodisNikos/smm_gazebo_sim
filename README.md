

https://github.com/user-attachments/assets/7f8d9ef1-87b9-4d73-a6ad-d6121ad4e104

# SMM Gazebo Simulation (smm_gazebo_sim)

![ROS2](https://img.shields.io/badge/ROS2-Kilted-blue)
![Gazebo Sim](https://img.shields.io/badge/Gazebo%20Sim-Ionic-orange)
![Status](https://img.shields.io/badge/status-active%20development-orange)
![License](https://img.shields.io/badge/license-BSD--3--Clause-green)

Core pkg for Gazebo simulation for Serial Metamorphic Manipulators (SMM) in ROS2. Gazebo Ionic.

## Overview

This package provides the simulation pipeline for the Serial Metamorphic Manipulator (SMM) in Gazebo Sim using `ros2_control`. It is designed to work in direct cooperation with the `smm_synthesis` package.

## Features

- Automatic generation of robot structure and parameters
- Dynamic (runtime) configuration of controllers based on the synthesized anatomy
- Spawn and control the robot in Gazebo Sim

## Important Notice

This package does not generate robot structure itself — it consumes the outputs of `smm_synthesis`. 

## Pipeline Overview

Currently the simulation pipeline is composed of two sequential launch stages:

- [1] smm_synthesis (structure + data generation)
- [2] smm_gazebo_sim (simulation + control)

### Structure synthesis (smm_sythesis)

```text
ros2 launch smm_synthesis master_synthesis_ndof.launch.py \
  data_dir:=~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml \
  xacro_path:=~/ros2_ws/src/smm_class_pkgs/smm_synthesis/urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro
```

All files are generated and stored in:

```text
~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml/
```

Generated files from `master_synthesis_ndof`:

```text
assembly.yaml                → active structure parameters
gsai0.yaml                   → active joint frames
gsli0.yaml                   → link CoM frames
Mscomi0.yaml                 → spatial inertia matrices
gst0.yaml                    → TCP transform
xi_ai_anat.yaml              → active twists
gspj0.yaml                   → passive joint frames
xi_pj_anat.yaml              → passive twists
q_pj_anat.yaml               → pseudo joint angles
active_joint_names.yaml      → ACTIVE ros2_control joint list  ← CRITICAL
```

### Simulation and Control (smm_gazebo_sim)

```text
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  controller_type:=position
  ```
- This launch file reads: `active_joint_names.yaml` and defines at runtime the exact controllable joints for the current robot anatomy.

- Executes the generator scripts that produce all control-essential config/plugin(xacro) files:

```text
generated_gz_ros2_control.xacro
generated_smm_controllers.yaml
```

- Builds robot_description. This dynamically inserts `gz_ros2_control system plugin`, hardware interfaces, joint interfaces.

```text
use_gz_ros2_control := true
gz_ros2_control_xacro := generated file
```

- Starts Gazebo Sim, spawns robot and starts ros2_control.

- Supported controller types (to be updated):

```text
controller_type:=position
controller_type:=velocity
controller_type:=effort
```

## How to implement for 3-6 DoF cases

### 3dof:

```text
ros2 launch smm_synthesis master_synthesis_ndof.launch.py \
  data_dir:=~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml \
  xacro_path:=~/ros2_ws/src/smm_class_pkgs/smm_synthesis/urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro

ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  xacro_path:=~/ros2_ws/src/smm_class_pkgs/smm_synthesis/urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
  controller_type:=position
```

### 6dof:

```text
ros2 launch smm_synthesis master_synthesis_ndof.launch.py \
  data_dir:=~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml \
  xacro_path:=~/ros2_ws/src/smm_class_pkgs/smm_synthesis/urdf/6dof/smm_structure_anatomy_assembly_6dof.xacro

ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  controller_type:=position
```

## Current status

- Dynamic structure synthesis
- Automatic joint extraction
- Runtime controller generation
- Gazebo Sim integration
- ros2_control integration
- Stable position control

## Gazebo Simulator

![Gazebo View](doc/images/6dof-spawn-control-position.png)

- Simple spawn with position controllers.

## Robotic Massage Task — Compliant Contact Interaction

A robotic massage simulation benchmark for evaluating Cartesian
Robust Impedance Control (RIC) on Serial Metamorphic Manipulators
(SMMs) in Gazebo Sim.

The current implementation demonstrates simultaneous tangential
position tracking and normal contact force regulation along a
three-dimensional ellipsoidal surface.

### Implemented Features

- Cartesian Robust Impedance Controller (RIC-R6).
- Analytical ellipsoidal surface trajectory generation.
- Configuration-dependent inverse kinematics and workspace validation.
- Collision screening and singularity avoidance.
- Automatic approach, contact detection, force regulation,
  massage stroke, retraction and return to home.
- Adaptive normal force regulation.
- Adaptive tangential trajectory speed.
- Compliant environment interaction using a custom Gazebo system plugin.
- Simulated K3D40 force sensor feedback.
- Automatic experimental data logging and visualization.

### Compliant Environment Model

The compliant target is represented by a simplified unilateral
spring-damper contact model with regularized friction.

The contact plugin applies the calculated interaction force directly
to the massage tool in Gazebo. The controller receives interaction
force measurements through the simulated force sensor pipeline.

| Parameter | Value |
|---|---:|
| Ellipsoid semi-axes | 0.32, 0.20, 0.06 m |
| Massage tool radius | 25 mm |
| Environment stiffness | 5000 N/m |
| Environment damping | 30 Ns/m |
| Friction coefficient | 0.30 |
| Physics timestep | 1 ms |
| Controller frequency | 1000 Hz |
| Outer force regulation frequency | 50 Hz |

The compliant model is intended for robotic interaction simulations
and does not constitute a validated biomechanical human tissue model.

### Experimental Results

The compliant interaction benchmark was successfully executed with
the 3-DOF SMM using RIC-R6 and a desired normal force of 2 N.

| Performance indicator | Result |
|---|---:|
| Desired normal force | 2 N |
| Mean measured normal force | 1.990 N |
| Normal force RMSE | 0.017 N |
| Peak measured normal force | 2.036 N |
| Tangential tracking RMSE | 0.576 mm |
| Maximum tangential tracking error | 1.043 mm |
| Nominal stroke duration | 20 s |
| Actual adaptive stroke duration | 26.186 s |
| Trajectory completion | 100% |

### How to Run

#### 1. Prepare the environment

The following example assumes ROS 2 Kilted, Gazebo Sim 9, the
required SMM packages and the corresponding synthesized robot
kinematic and dynamic data are available.

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_ws/install/setup.bash

PKG=$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim

cd "$PKG/tasks/massage"
```

#### 2. Build the compliant contact plugin

```bash
cmake -S compliant_contact \
  -B compliant_contact/build \
  -DCMAKE_BUILD_TYPE=Release

cmake --build compliant_contact/build -j2

ctest --test-dir compliant_contact/build --output-on-failure
```

#### 3. Prepare the massage trajectory

The offline planning pipeline consists of:

- `massage_surface_path.py`
- `massage_contact_plan.py`
- `massage_approach_plan.py`

A valid robot URDF and the corresponding synthesis YAML files are
required. Generate the planning mesh and execute the offline
planning pipeline before running the interaction task.

The resulting approach plan must report PASS and match the current
robot configuration and planning world.

See the [mesh and offline screening instructions](tasks/massage/m07_mesh_update/README.md)
for additional details.

#### 4. Generate the compliant simulation world

```bash
python3 massage_compliant_world.py \
  --sdf ../../worlds/smm_interaction_massage_mesh.sdf \
  --urdf results/model/robot.urdf \
  --plugin compliant_contact/build/libsmm_compliant_contact.so \
  --out-sdf ../../worlds/smm_interaction_massage_compliant.sdf \
  --stiffness 5000 \
  --damping 30 \
  --friction 0.30
```

#### 5. Launch the simulator

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PKG/tasks/massage/compliant_contact/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

ros2 launch smm_gazebo_sim \
  spawn_smm_gazebo_control.launch.py \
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

The RIC-R6 controller configuration used in this experiment is:

| Controller parameter | Value per Cartesian axis |
|---|---:|
| Impedance mass | 2.5 |
| Impedance damping | 120 |
| Impedance stiffness | 1600 |
| Lambda | 15 |
| k1 | 20 |
| k2 | 5 |

The internal external-wrench compensation option is disabled
(`use_external_wrench: false`), since force regulation is performed
by the outer Cartesian reference adaptation loop.

#### 6. Execute the massage task demo for Robust Impedance Controller and compliant ellipsoid surface model

Spawn robot with robust impedance controller.

```bash
ros2 launch smm_gazebo_sim   spawn_smm_gazebo_control.launch.py   controller_type:=cartesian_robust_impedance   run_synthesis:=false   data_dir:="$HOME/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml"   xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro   world:="$PKG/worlds/smm_interaction_massage_compliant.sdf"   initial_joint_positions:="[0.0,0.0,-0.6]"   activate_controller:=true   start_k3d40_force_pipeline:=true   k3d40_force_sign:=1.0   k3d40_raw_to_sensor_matrix:=1,0,0,0,0,1,0,-1,0   start_rqt_plot:=false
```

In a separate sourced terminal, navigate to `tasks/massage`.

```bash
python3 massage_trajectory_force_regulator_v4.py   --plan-dir results/approach_plan_mesh_ode   --urdf results/model/robot.urdf   --sdf ../../worlds/smm_interaction_massage_mesh.sdf   --runtime-manifest ../../worlds/smm_interaction_massage_compliant.manifest.json   --normal-force 2.0   --tangential-force-limit 10.0   --normal-peak-headroom 3.5   --stroke-duration 20.0   --recovery-timeout 5.0   --out results/m09_v4_compliant_2N_20s_v2   --execute   --plot
```

Replace the plan directory with the matching offline PASS plan
generated for your robot configuration. Use a fresh output directory
for each experiment.

Omit `--execute` to perform preflight checks without commanding motion.

Generated plans, robot description exports, simulation worlds and
experimental results must be generated locally.

##### Demonstration video

[![Robotic Massage Demonstration](doc/massage/massage_demo_1.png)]((https://github.com/user-attachments/assets/1693e82e-ab9a-4b98-8454-ce061e0742ca))

##### Tangential Position and Normal Force Tracking

![Massage Stroke Tracking](doc/massage/m09_stroke_tracking.png)

##### Complete Interaction Task Response

![Massage Task Response](doc/massage/m09_trajectory_force.png)

### Further Documentation

See the [M09 compliant interaction implementation guide](tasks/massage/README_M09_compliant.md)
for detailed configuration, diagnostic commands, contact model
equations and execution instructions.

## License

This project is licensed under the BSD 3-Clause License. See the [LICENSE](LICENSE) file for details.
