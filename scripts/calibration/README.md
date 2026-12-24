# SMM calibration toolkit (ROS 2 Kilted / Gazebo)

Copy this `calibration` directory under `smm_gazebo_sim/scripts/`. Run the scripts with Python from that directory after sourcing the workspace. Requires ROS 2 Python packages (`rclpy`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `tf2_ros`), NumPy, Matplotlib and an interactive desktop for plots. No CMake changes required. All tools assume the 3-DoF RIC's current topics and `world` frame. The five new diagnostics use simulation time and require `/clock`; the existing force plot uses message stamps. Keep the simulation running (not paused). At low real-time factor, a few simulation seconds can take much longer in wall time. Captures have a 300 s wall timeout by default. Run each new capture in a separate process and use unique `--output` prefixes. Never run multiple reference generators at once.

## Run order

1. Start the existing Gazebo/RViz RIC launch with `start_k3d40_force_pipeline:=true`, `k3d40_force_sign:=1.0`, `k3d40_raw_to_sensor_matrix:=1,0,0,0,0,1,0,-1,0`, 3-DoF Xacro and `smm_interaction_massage_test.sdf`. Wait for tare and controller activation with no contact or applied wrench. Do not separately start a second bridge or transform node.
2. `python3 force_calibration_plot.py --window 60` — press B on the figure when stationary and unloaded; plot-only baseline. Press R to clear. It plots raw/world components, magnitudes, baseline-subtracted world force and TCP displacement. Restart if simulation time resets.
3. `python3 cartesian_incremental_reference_node.py --ros-args -p use_sim_time:=true -p delta_xyz:='[0.0, -0.02, 0.0]' -p steps:=10 -p condition_limit:=500.0` — measured initial pose, ten 2 mm targets. Verify `PoseStamped` current/command topics and `Float64` condition topic first. Only this script publishes commands. Stopping or aborting it does not cancel the controller's last reference. If torque saturation or instability occurs, stop simulation; not a safety controller or collision/singularity planner.
4. `python3 force_axis_validation.py --expected 5 0 0 --output poseB_posX` — prompts for unloaded and then loaded capture; apply a known world force externally in another terminal. Repeat all axes and signs at several poses. Error bars are combined sample standard deviations, not confidence intervals. Compare pose shift and account for uncorrected gravity. Clear persistent force after every experiment.
5. `python3 payload_gravity_calibration.py --poses 6 --output gravity_fit` — capture unloaded stationary poses with different sensor orientations. Move in another terminal using the incremental generator. Fits raw fixed bias b and world fixed force g using raw=b+(sign*R*C)^T*g. Uses latest TF at stationary pose; reject moving/contact captures and poor conditioning. Rank <6 or large condition means insufficient orientation diversity; do not use fitted parameters. The fit is in-sample, no parameters are written to the operational node. Validate on new poses. Effective mass assumes gravity-only world load. No inertial compensation.
6. `python3 force_tf_timing_check.py --seconds 10 --wait 0.15` — rates based on header stamps, latest TF age at raw callback, exact transform availability immediately and after a delay; measures this diagnostic listener, not internal transform-node latency. Move slowly during test. Nearest raw/output stamp distances are not exact sample pairings. No changes to operational TF.
7. `python3 cartesian_conditioning_plot.py --window 30 --limits 80 55 55` — live desired and actual pose, error, condition, singular values, commanded effort, force. Uses `desired_cartesian_state_out` for desired state, `JointState.position` for singular values and `JointState.effort` for commanded effort; headerless condition uses receipt sim time. Nonfinite condition/sigma omitted on log axes; inspect CSV too. Outputs CSV on exit. Historical condition and effort limits are reference lines only, not active safety guards. If plotting slows Gazebo, run one plot at a time.
8. `python3 impedance_response_analysis.py --axis x --force 5 --mass 2.5 --damping 90 --stiffness 1200 --output nominal_x_5N` — for later, after gravity/TF fixes and controller review. Hold constant reference, capture baseline, apply force once prompted and leave applied until capture ends. The script compares a nominal analytical step with measured displacement; detects onset from measured force and estimates tail means/effective stiffness. Check plateau and settling visually. No automated assertion that robust control reproduces nominal model. It does not apply or clear forces, tune gains or change controller modes.

## Physical force command (separate terminal)

```bash
ros2 launch smm_gazebo_sim test_interaction_1.launch.py world:=smm_world model:=smm link:=tcp_contact_link force_x:=5.0 force_y:=0.0 force_z:=0.0
```

Stop the test and explicitly clear the persistent force:

```bash
gz topic -t /world/smm_world/wrench/clear -m gz.msgs.Entity -p 'name: "smm::tcp_contact_link" type: LINK'
```

## Verification

Python syntax checked for all files; ROS 2 and Gazebo runtime testing on the target machine is required. Existing transform and controller code are unchanged. Topics and fields were cross-checked against the saved RIC C++ source, not a live graph. All new scripts are independent subscribers, with the shared `calibration_common.py` module kept in the same folder. Capture files are local CSV/NPZ/PNG outputs, not changes to ROS configuration. Do not use these tools as real-robot safety systems.
