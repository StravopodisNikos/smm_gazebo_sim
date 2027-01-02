# RAC rectangle pilot — implementation/test notes

This is a pilot for Gazebo Kilted, 3 active revolute joints, and the existing
`smm_controllers/CartesianRobustInvDynStarController`. It changes no
controller gains and has no massage-specific dependencies. The final controller
README and technical report should be written after successful live runs.

## Current simulation already running

From the SMM Gazebo package directory:
```bash
cd tasks/free_motion
python3 cartesian_rectangle_benchmark.py --anatomy B --side 0.10 --side-duration 15 --execute --plot
```
Replace B with the actual current synthesis label; labels do not select
anatomies. Remove --execute for a no-motion live preflight. The script assumes
the running world is the installed smm_empty_world.sdf: use --world to specify
the actual SDF if necessary. Only an explicit static ground plane is supported;
unknown world objects are rejected. Do not insert or move obstacles.

## One-call launch (after installing the new launch file via colcon)

Stop the existing simulation first. Build the package if needed to install the
new launch file, then source the overlay:
```bash
cd ~/ros2_ws
colcon build --packages-select smm_gazebo_sim --symlink-install
source install/setup.bash
ros2 launch smm_gazebo_sim smm_cartesian_benchmark.launch.py \
  anatomy:=B run_synthesis:=true side:=0.10 side_duration:=15.0 execute_task:=true
```
Default launch behavior is no motion. The executor checks the active RAC and
live model/feedback before issuing references. Launch shuts down on executor
failure and leaves Gazebo/RViz running on success or preflight pass.
There is no need to change generated smm_data files manually.

## Placement

- side / side_y: 0.10–0.20 m; omit side_y for a square.
- side_duration: seconds *per side* (5–30); default 15.
- home_q: three initial active joint positions (launch).
- start_xyz: exact world corner, JSON triple in launch or three floats on CLI.
- direction: pp, pn, np, nn (signs of X and Y motion), or auto.
- placement: auto first tries current TCP, then feasible candidate anchors from
  FK of a bounded joint seed grid; home restricts to current TCP.
- search_seeds / seed_step: broaden the placement search without changing gains.
- transit_duration: seconds per approach and return; default 20.

A fixed start_xyz and fixed direction permit the same physical rectangle across
anatomies, if feasible. Auto may move the rectangle or choose a different
direction; report the actual corners in comparisons. Joint quintic approach/
return is screened independently; the rectangle itself is Cartesian XY at
constant height, with a quintic time law on each edge. Every sent orientation
is obtained from the screened 3R FK, not an independently constrained attitude.
The controller receives pose references only (no added velocity channel or
wrench injection).

## Results

A fresh UTC-stamped results/anatomy_LABEL/RIDOSC_STAR_... directory is always created.
rectangle_summary.json includes live controller parameters, URDF and synthesis
hashes, chosen actual rectangle, success/failure, force-independent tracking
metrics and sampled torque/velocity/condition guards.
rectangle_plan.json and rectangle_plan.csv contain the offline screening.
rectangle_tracking.csv and rectangle_diagnostics.jsonl contain timed live
samples and discovered RIDOSC_STAR diagnostics (plus manipulability topics if already
published). Diagnostic types are discovered from ROS; raw fields are retained
even if a message cannot be reduced to three plotted components. Two PNGs
are produced with --plot. The synthesis snapshot is read-only to the source.

## Tests conducted when preparing this pilot

- Python syntax compilation and offline CLI checked.
- Saved Anatomy B expanded URDF: offline 0.10 m square, 15 s per edge, joint
  approach/return 20 s each, start [-0.48838958,-0.21107833,0.37190468] m,
  direction np: PASS, 10001 reference samples, max condition 11.370,
  reference peak joint speeds [0.02854,0.03702,0.09794] rad/s.
  The ground-only test SDF was constructed from the saved simulation ground
  model. This does not constitute a live Gazebo controller test.
- Saved older Anatomy A fixture: the default placement search did not pass;
  broader search (`--search-seeds 80 --seed-step 0.5`) found a passing 0.10 m
  square with the same 15 s per edge and 20 s each transit, 10001 reference
  samples, max condition 68.787, reference peak speeds
  [0.04687,0.09375,0.11396] rad/s, start
  [-0.46996035,-0.06880125,0.40062633] m, direction pp. These two fixture
  squares have different placement/direction. No live controller result
  is inferred from either offline pass.
- Plot function tested with synthetic data (not a measured experiment).
- ROS/Gazebo unavailable in the preparation workspace; the live executor
  and launch integration require the user's first runtime validation.

These safeguards are sampled simulation checks, not an emergency stop or
hardware/human-contact safety system. On direct-executor ABORT, stop/pause
Gazebo because the effort controller may keep its last command.
