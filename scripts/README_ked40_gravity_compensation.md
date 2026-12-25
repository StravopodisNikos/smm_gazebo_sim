# M12 — anatomy-independent K3D40 payload gravity compensation

This update replaces only `scripts/k3d40_wrench_transform_node.py` in
`smm_gazebo_sim`. No controller, URDF, synthesis data, offline planner, or
M09 safety limit is changed. Existing M10/M11 launch files continue to use
the same executable and topic names; gravity compensation is ON by default
for the simulated pipeline. The optional ROS parameter `gravity_compensation`
can be set to false in a custom launch to reproduce the legacy initial tare
model (the timestamp handling and overrange policy are still improved).

Before replacing, back up your actual local script. Stop existing Gazebo/RViz
launches, extract at the package root, rebuild the package and source it.

## Physics and conventions

For a stationary rigid distal load, the measured sensor-frame force comprises
external force + payload weight projected into the current sensor frame +
a constant sensor bias. After the existing sign and raw-axis mapping, subtract
`R_world_sensor.T * (mass * gravity_world)` **before** estimating the startup
bias. Freeze this bias after calibration. Each measurement is then corrected
and rotated into world. This is a force-only sensor: no torque is invented.

Read the current expanded `robot_description` through the robot state
publisher parameter service. Walk downstream of the sensed fixed joint
(default `force_sensor_meas_frame__massage_tool`) and sum rigid distal link
masses including the TCP contact marker, but not the upstream sensor housing.
Reject missing, invalid or articulated payload models instead of guessing.
With the earlier verified model, 0.211 kg tool + 0.001 kg marker = 0.212 kg and
weight 2.079720 N. The actual current mass is printed at every startup.

The default gravity vector (world coordinates) [0,0,-9.81] m/s^2 matches the
massage world. If a custom world changes gravity, pass the matching
`gravity_world_m_s2` parameter in the sensor node launch. This is not a full
inertial or dynamic wrench observer. Acceleration-dependent tool reactions,
actual contact, sensor noise and modeling errors are not removed.

At startup the existing 100-sample tare collects gravity-free residuals
only after recent stationary joint-velocity feedback, with individual
residuals <= 0.5 N and per-axis standard deviation <= 0.15 N. Initial home
must be contact-free. An invalid or excessive residual keeps the node from
publishing controller force; correct sign, model, time or calibration first.
No automatic re-taring during motion. Do not start it during contact.

Raw measurement timestamps and time-matched TF are retained. The bounded
queue waits for TF asynchronously and drops samples older than 85 ms; no
latest-TF substitution or timestamp refresh. If valid feedback is lost,
M09's existing freshness checks stop publishing targets. Raw/corrected axis
overrange drops the sample instead of hiding it with saturation; there is no
additional force smoothing. Existing per-axis deadband is retained. Gazebo
stops on the existing M10 abort path. These software checks are not a physical
emergency stop.

## Diagnostics and tests

`python3 scripts/k3d40_wrench_transform_node.py --self-test` (no ROS needed)

`python3 scripts/k3d40_wrench_transform_node.py --check-urdf PATH` prints the
model payload for the default sensor joint from a saved expanded URDF.

Expected startup logs: `M12 payload model PASS` and `M12 TARE PASS`.
Telemetry (WrenchStamped, world, original sim timestamp):

- `/smm/k3d40_force_sensor_sim/raw_wrench`: unchanged bridge output (Gazebo axes).
- `/smm/k3d40_force_sensor_sim/uncompensated_world`: signed/remapped, before subtraction.
- `/smm/k3d40_force_sensor_sim/gravity_world`: predicted payload weight.
- `/smm/k3d40_force_sensor_sim/compensated_world_unfiltered`: after gravity and frozen bias, before deadband.
- `/smm_cartesian_controller/external_wrench`: same existing output consumed by M09.

Reuse the previously prepared M11 directory after changing this script; the
physics/model planning inputs have not changed. Start with `execute_task:=false`
and check that both M12 startup messages and M09 live preflight pass. Then
restart using that directory with `execute_task:=true`, 2 N / 20 s. Keep the
1 N free-motion guard unchanged. Only increase desired force after successful
contact acquisition, stroke, release and home return. Run in Gazebo only.

Validation here: Python compilation, pure math tests with changing quaternion,
nonidentity mapping, sign and known contact, mass parsing against previous
expanded URDF, and mock ROS service/TF/tare/timeout transport checks. Real
ROS2/Gazebo timing and current anatomy B signal behavior require live testing.
