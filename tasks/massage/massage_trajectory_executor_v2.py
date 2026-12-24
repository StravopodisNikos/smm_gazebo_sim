#!/usr/bin/env python3
"""M06 v2: individually retimed Cartesian approach, hover stroke, and return (Gazebo only).
Default is live preflight, NO commands. --execute arms the three free-space stages.
Requires the existing M04 massage_approach_plan.py and massage_surface_path.py.
The geometric and feedback guards are sampled checks, NOT a physical safety system.
An abort stops publishing, not the effort controller; pause/stop Gazebo if needed.
"""
import argparse
from array import array
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from massage_approach_plan import Robot, Screen, read_world, digest, rows_csv
from massage_ellipsoid_mesh import mesh_input_paths

STAGES = ("approach", "hover", "return")
P_COL = [f"tcp_{a}_m" for a in "xyz"]
Q_COL = [f"q{i}_rad" for i in range(1, 4)]
V_COL = [f"qd{i}_rad_s" for i in range(1, 4)]
R_COL = [f"tcp_q{a}" for a in "xyzw"]
C_COL = [f"center_{a}_m" for a in "xyz"]


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def verify_inputs(report):
    for filename, sha in report["input_sha256"].items():
        p = Path(filename)
        require(p.is_file() and digest(p) == sha, f"Missing/changed screened input: {p}")


def require_digest(report, path):
    require(digest(path) in report["input_sha256"].values(),
            f"{path} does not match the M04 input fingerprints")


def comparable_urdf(xml):
    # The only XML content ignored is initial_value under ros2_control position
    # state interfaces. Comments and indentation are irrelevant to the model.
    root = ET.fromstring(xml)
    for si in root.findall("./ros2_control/joint/state_interface[@name='position']"):
        for param in si.findall("param[@name='initial_value']"):
            si.remove(param)
    return ET.canonicalize(ET.tostring(root, encoding="unicode"), strip_text=True)


def check_live_model(planned, live_xml, names, home):
    require(comparable_urdf(planned.read_text()) == comparable_urdf(live_xml),
            "Live URDF differs from screened URDF beyond initialization tags. Replan.")
    live = ET.fromstring(live_xml)
    control = live.find("./ros2_control[@name='SMMGazeboSystem']")
    require(control is not None, "Missing SMMGazeboSystem")
    for name, pos in zip(names, home):
        joint = next((j for j in control.findall("joint") if j.get("name") == name), None)
        require(joint is not None, f"Missing live joint {name}")
        tag = joint.find("./state_interface[@name='position']/param[@name='initial_value']")
        require(tag is not None and abs(float(tag.text) - pos) <= 1e-10,
                f"Wrong live initial_value for {name}")


def read_stage(directory, name, report, robot, sign):
    path = directory / f"{name}_screening.csv"
    arr = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    cols = ["time_s", *Q_COL, *V_COL, *P_COL, *R_COL, *C_COL,
            "world_sep_bound_m", "self_sep_bound_m", "joint_margin_rad",
            "tcp_condition", "center_condition", "tcp_det", "pass"]
    require(all(c in arr.dtype.names for c in cols), f"Invalid columns: {path}")
    values = np.column_stack([arr[c] for c in cols])
    stage = report["stages"][name]
    require(stage["result"] == "PASS" and
            len(arr) == stage["planned_samples"] == stage["checked_samples"] and
            stage["failed_samples_checked"] == 0 and
            np.isfinite(values).all() and np.all(arr["pass"] == 1),
            f"Not a complete PASS stage: {path}")
    t = np.asarray(arr["time_s"])
    q = np.column_stack([arr[c] for c in Q_COL])
    p = np.column_stack([arr[c] for c in P_COL])
    rot = np.column_stack([arr[c] for c in R_COL])
    center = np.column_stack([arr[c] for c in C_COL])
    require(len(t) >= 2 and abs(t[0]) < 1e-8 and np.all(np.diff(t) > 0),
            f"Invalid stage time grid: {path}")
    require(np.all(arr["tcp_det"] * sign > 0) and
            np.all(arr["tcp_condition"] <= report["condition_limit"]) and
            np.all(arr["center_condition"] <= report["condition_limit"]) and
            np.all(arr["world_sep_bound_m"] >= report["world_margin_m"] - 1e-9) and
            np.all(arr["self_sep_bound_m"] >= report["self_margin_m"] - 1e-9),
            f"Recorded screening guards failed: {path}")
    require(np.all(q >= robot.lo) and np.all(q <= robot.hi),
            f"Recorded joint limits failed: {path}")
    # Recompute the FK of every sample, independently of the CSV pose columns.
    for i, qi in enumerate(q):
        W, pi, ci, J, Jc = robot.fk(qi)
        quat = Rotation.from_matrix(W["tcp"][:3, :3]).as_quat()
        require(np.linalg.norm(pi-p[i]) < 1e-6 and np.linalg.norm(ci-center[i]) < 1e-6
                and min(np.linalg.norm(quat-rot[i]), np.linalg.norm(quat+rot[i])) < 1e-6
                and np.linalg.det(J)*sign > 0
                and max(np.linalg.cond(J), np.linalg.cond(Jc)) <= report["condition_limit"],
                f"{name}: FK/branch inconsistency at row {i}")
    return {"t": t, "q": q, "p": p,
            "qd": np.column_stack([arr[c] for c in V_COL]),
            "path": path, "sha256": digest(path)}


def load_plan(a):
    report_path = a.plan_dir / "approach_plan.json"
    report = json.loads(report_path.read_text())
    require(report["result"] == "PASS", "Approach plan was not OVERALL PASS")
    verify_inputs(report)
    require_digest(report, a.urdf)
    require_digest(report, a.sdf)
    for mesh_path in mesh_input_paths(a.sdf):
        require(report['input_sha256'].get(str(mesh_path)) == digest(mesh_path),
                f'Collision mesh missing from screened input fingerprints: {mesh_path}')
    # Check that the actual synthesis inputs recorded by the contact planner
    # still match; a change to the anatomy or files invalidates the run.
    cp_paths = [Path(p) for p in report["input_sha256"] if Path(p).name == "contact_plan.json"]
    require(len(cp_paths) == 1, "Missing contact plan provenance")
    cp = json.loads(cp_paths[0].read_text())
    require(cp["result"] == "PASS" and cp["dof"] == 3, "Invalid 3-DOF contact plan")
    verify_inputs(cp)
    names = report["joint_names"]
    home = np.asarray(report["home_q_rad"], float)
    robot = Robot(a.urdf, names)
    require(home.shape == (3,) and np.isfinite(home).all(), "Bad home vector")
    _, home_p, _, J, _ = robot.fk(home)
    sign = np.sign(np.linalg.det(J))
    require(sign != 0 and sign == np.sign(report["home_tcp_det"]), "Invalid home branch")
    data = {n: read_stage(a.plan_dir, n, report, robot, sign) for n in STAGES}
    # The M04 report hashes its input CSVs, not its screening outputs.
    # Recover the exact hover samples and reconstruct the two quintic stages.
    hp=[Path(p) for p in report["input_sha256"] if Path(p).name=="hover.csv"]
    require(len(hp)==1,"Missing hashed hover input")
    ht,hq,_,_=rows_csv(hp[0])
    require(np.array_equal(ht,data["hover"]["t"]) and
            np.allclose(hq,data["hover"]["q"],atol=1e-10,rtol=0),
            "Screening hover does not match the hashed contact-planner input")
    for label,q0,q1 in (("approach",home,hq[0]),("return",hq[-1],home)):
        d=data[label]
        u=d["t"]/d["t"][-1]
        q_expected=q0+(10*u**3-15*u**4+6*u**5)[:,None]*(q1-q0)
        require(np.allclose(d["q"],q_expected,atol=1e-10,rtol=0),
                f"{label} is not the screened quintic path")
    endpoints = [data["approach"]["q"][0], data["return"]["q"][-1]]
    require(all(np.linalg.norm(q-home, ord=np.inf) < 1e-7 for q in endpoints),
            "Home endpoints do not match report")
    for l, r in zip(STAGES, STAGES[1:]):
        require(np.linalg.norm(data[l]["q"][-1]-data[r]["q"][0], ord=np.inf) < 1e-7,
                f"Discontinuous stage boundary: {l}/{r}")
    scene, planes = read_world(a.sdf)
    # Preserve the M04 collision exclusions; smaller runtime world margin
    # allows bounded tracking error while retaining positive clearance.
    require(0 < a.world_guard_m <= report["world_margin_m"], "Invalid runtime world margin")
    require(0 < a.self_guard_m <= report["self_margin_m"], "Invalid runtime self margin")
    screen = Screen(robot, scene, planes, a.world_guard_m, a.self_guard_m)
    print(f"OFFLINE INPUT CHECK PASS: {names}, home={home.tolist()}, TCP={home_p.tolist()}")
    for n, d in data.items():
        print(f"  {n}: {len(d['t'])} samples, {d['t'][-1]:.3f} planned sim s")
    return report, robot, screen, data, home, home_p, sign


def configure_timing(a, robot, data):
    """Time-scale existing paths, rejecting any planned joint-speed violation.

    Check both the recorded instantaneous velocities and the segment slopes
    actually used by the interpolator. This does not certify dynamic tracking
    or continuous swept-volume safety; all measured guards remain enabled.
    """
    durations = (a.stage_durations if a.stage_durations is not None
                 else [data[n]["t"][-1]*a.time_scale for n in STAGES])
    limit = np.minimum(robot.vmax, .25)
    for name, duration in zip(STAGES, durations):
        d = data[name]
        duration = float(duration)
        require(np.isfinite(duration) and duration > 0, f"{name}: invalid duration")
        require(duration*a.hz >= 2, f"{name}: insufficient reference updates")
        scale = duration/float(d["t"][-1])
        segment_qd = np.diff(d["q"], axis=0)/np.diff(d["t"])[:,None]
        peak = np.maximum(np.max(abs(d["qd"]), axis=0),
                          np.max(abs(segment_qd), axis=0))/scale
        require(np.isfinite(peak).all() and np.all(peak <= limit+1e-10),
                f"{name}: retiming exceeds planned joint-speed limit; "
                f"peak={peak.tolist()}, limit={limit.tolist()}")
        d["duration_s"] = duration
        d["time_scale"] = scale
        d["peak_reference_joint_speed_rad_s"] = peak.tolist()
        print(f"TIMING PASS {name}: {duration:.3f} sim s; "
              f"peak qdot [rad/s]={np.round(peak,6).tolist()}")


def target(robot, data, plan_t):
    q = np.array([np.interp(plan_t, data["t"], data["q"][:, i]) for i in range(3)])
    W, p, _, _, _ = robot.fk(q)
    quat = Rotation.from_matrix(W["tcp"][:3, :3]).as_quat()
    return q, p, quat


def ordered(msg, names, field):
    v = getattr(msg, field)
    require(len(msg.name) == len(v) and len(set(msg.name)) == len(msg.name),
            f"Incomplete/duplicate JointState {field}")
    require(all(n in msg.name for n in names), f"JointState missing active joints: {field}")
    out = np.array([v[list(msg.name).index(n)] for n in names], float)
    require(np.isfinite(out).all(), f"Nonfinite JointState {field}")
    return out


def xyz(v):
    out = np.array([v.x, v.y, v.z], float)
    require(np.isfinite(out).all(), "Nonfinite vector feedback")
    return out


def plot_results(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True,
                                   dtype=None, encoding="utf-8"))
    if not len(d):
        return
    fig, ax = plt.subplots(5, 1, figsize=(11, 12), sharex=True)
    t = d["elapsed_sim_s"]
    for k in "xyz":
        ax[0].plot(t, 1000*d[f"p_{k}_m"], label=f"{k} measured")
        ax[0].plot(t, 1000*d[f"ref_{k}_m"], "--", label=f"{k} desired")
        ax[3].plot(t, d[f"force_{k}_N"], label=k)
    ax[1].plot(t, d["error_mm"], label="TCP error")
    for i in range(1, 4):
        ax[2].plot(t, d[f"tau{i}_Nm"], label=f"J{i}")
    ax[4].plot(t, d["condition"], label="controller")
    ax[4].plot(t, d["fk_condition"], "--", label="URDF FK")
    for a, label in zip(ax, ("Position [mm]", "Error [mm]", "Command torque [Nm]",
                             "Measured force [N]", "Jacobian condition")):
        a.set_ylabel(label)
        a.grid(alpha=.25)
        a.legend(ncol=3, fontsize=8)
    ax[-1].set_xlabel("Simulation time [s]")
    fig.tight_layout()
    fig.savefig(path.with_name("m06_tracking.png"), dpi=160)
    plt.close(fig)


def run(a, plan):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from geometry_msgs.msg import PoseStamped, WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from rosgraph_msgs.msg import Clock
    from controller_manager_msgs.srv import ListControllers

    report, robot, screen, data, home, home_p, sign = plan
    names = robot.names
    ns = "/smm_cartesian_controller"
    command = ns + "/desired_cartesian_state"
    a.out.mkdir(parents=True, exist_ok=True)
    require(not (a.out/"m06_summary.json").exists(), "Choose a fresh --out directory")
    rclpy.init(args=[])
    n = Node("massage_trajectory_executor")
    states, received = {}, {}
    sim = [None]
    last_clock_wall = [time.monotonic()]
    clock_error = [False]
    rows = []
    result = "ABORT"
    reason = "Not completed"
    started = None
    log_file = None
    log_writer = None
    pub = None
    sent = False
    state_log = a.out / "m06_tracking.csv"
    metadata = {"result": "RUNNING", "execute": a.execute, "stage_order": list(STAGES),
                "time_scale": a.time_scale if a.stage_durations is None else None,
                "stage_durations_s": {k:v["duration_s"] for k,v in data.items()},
                "stage_peak_reference_joint_speed_rad_s":
                    {k:v["peak_reference_joint_speed_rad_s"] for k,v in data.items()},
                "joint_names": names,
                "screening_csv_sha256": {k:v["sha256"] for k,v in data.items()},
                "guards": {"error_mm":a.error_guard_mm,"joint_error_rad":a.joint_guard_rad,
                           "force_N":a.force_guard_N,"world_margin_m":a.world_guard_m,
                           "self_margin_m":a.self_guard_m,"condition_limit":a.condition_limit},
                "planned_urdf_sha256": digest(a.urdf), "sdf_sha256": digest(a.sdf),
                "approach_plan_sha256": digest(a.plan_dir/"approach_plan.json")}
    (a.out/"m06_summary.json").write_text(json.dumps(metadata,indent=2)+"\n")

    def clock_cb(msg):
        now = msg.clock.sec + 1e-9*msg.clock.nanosec
        if sim[0] is not None and now < sim[0]-1e-8:
            clock_error[0] = True
        if sim[0] != now:
            last_clock_wall[0] = time.monotonic()
        sim[0] = now
        states["clock"] = msg

    def cb(key):
        def receive(msg):
            states[key] = msg
            received[key] = (time.monotonic(), sim[0])
        return receive

    subs = [n.create_subscription(Clock, "/clock", clock_cb, qos_profile_sensor_data)]
    for key, typ, topic in (
            ("p",PoseStamped,ns+"/current_cartesian_state"),
            ("joint",JointState,"/joint_states"),
            ("condition",Float64,ns+"/jacobian_condition"),
            ("tau",JointState,ns+"/commanded_torque"),
            ("force",WrenchStamped,ns+"/external_wrench")):
        subs.append(n.create_subscription(typ,topic,cb(key),qos_profile_sensor_data))

    def spin():
        require(rclpy.ok(), "ROS shutdown")
        rclpy.spin_once(n, timeout_sec=.005)
        require(not clock_error[0], "Simulation clock reset")
        require(time.monotonic()-last_clock_wall[0] < a.wall_stall_s,
                "/clock stopped; no further references")

    def await_future(fut, label, timeout=30):
        deadline = time.monotonic()+timeout
        while not fut.done():
            require(time.monotonic() < deadline, f"Service timed out: {label}")
            spin()
        require(fut.result() is not None, f"Service failed: {label}")
        return fut.result()

    def get_params(node_name, keys):
        client = AsyncParameterClient(n, node_name)
        require(client.wait_for_services(timeout_sec=15), f"Parameters unavailable: {node_name}")
        res = await_future(client.get_parameters(keys), node_name)
        require(len(res.values) == len(keys), f"Missing parameters: {node_name}")
        result = {k: parameter_value_to_python(v) for k,v in zip(keys,res.values)}
        return {k: list(v) if isinstance(v, (array, tuple)) else v for k,v in result.items()}

    def ack_controller():
        client = n.create_client(ListControllers,"/controller_manager/list_controllers")
        require(client.wait_for_service(timeout_sec=15), "Controller manager unavailable")
        controllers = await_future(client.call_async(ListControllers.Request()),"list_controllers").controller
        matches = [c for c in controllers if c.name == ns[1:]]
        require(len(matches)==1 and matches[0].state=="active" and
                matches[0].type=="smm_controllers/CartesianRobustImpedanceController",
                "RIC is not the active expected controller")
        n.destroy_client(client)

    def fresh(key):
        if key not in received or sim[0] is None: return False
        wall, rx = received[key]
        return rx is not None and -1e-8 <= sim[0]-rx <= a.feedback_timeout_s and time.monotonic()-wall <= a.wall_stall_s

    def snapshot():
        require(all(fresh(k) for k in ("p","joint","condition","tau","force")),
                "Missing/stale pose, joint, condition, torque or force feedback")
        for key in ("p","force"):
            require(states[key].header.frame_id=="world", f"Unexpected {key} frame")
        for key in ("p","joint","tau","force"):
            stamp = states[key].header.stamp
            stamp_s = stamp.sec+stamp.nanosec*1e-9
            age = sim[0]-stamp_s
            # The torque diagnostic in this controller build uses wall time.
            # Only that topic may use either time domain; received freshness
            # is still checked for every topic above.
            if key == "tau" and not (-.05 <= age <= a.feedback_timeout_s):
                wall_age=time.time()-stamp_s
                require(-.05 <= wall_age <= 2.,
                        f"Invalid/stale torque wall stamp: {wall_age:.3f}s")
            else:
                require(-.05 <= age <= a.feedback_timeout_s,
                        f"Invalid/stale {key} stamp: {age:.3f}s")
        p = xyz(states["p"].pose.position)
        q = ordered(states["joint"],names,"position")
        dq = ordered(states["joint"],names,"velocity")
        tau = ordered(states["tau"],names,"effort")
        force = xyz(states["force"].wrench.force)
        cond = float(states["condition"].data)
        require(np.isfinite(cond) and 1 <= cond <= min(a.condition_limit,report["condition_limit"]),
                f"Controller Jacobian condition {cond}")
        require(np.linalg.norm(force) <= a.force_guard_N,
                f"Measured force {np.linalg.norm(force):.3f} N exceeds free-space guard")
        require(np.all(q>robot.lo+.05) and np.all(q<robot.hi-.05),"Measured joint margin < 0.05 rad")
        require(np.all(abs(dq)<=np.minimum(robot.vmax,.25)), "Measured joint speed exceeds guard")
        W,p_fk,_,J,Jc = robot.fk(q)
        kc = max(np.linalg.cond(J),np.linalg.cond(Jc))
        require(np.linalg.det(J)*sign>0 and kc<=min(a.condition_limit,report["condition_limit"]),
                "Measured joint branch or FK conditioning failed")
        require(np.linalg.norm(p-p_fk)<=.002, "Controller TCP vs URDF FK discrepancy >2 mm")
        world,selfgap,fail = screen.evaluate(W,allow_tool_contact=False)
        require(not fail, f"Measured geometry clearance guard: {fail[:1]}")
        return p,q,dq,tau,force,cond,float(np.linalg.cond(J)),world,selfgap

    def log(stage, plan_t, pose, qref, ref):
        nonlocal log_writer
        p,q,dq,tau,force,cond,kc,world,selfgap = pose
        e = 1000*(ref-p)
        row = dict(elapsed_sim_s=sim[0]-started,stage=stage,plan_time_s=plan_t,
                   error_mm=float(np.linalg.norm(e)), condition=cond,fk_condition=kc,
                   world_sep_bound_m=world,self_sep_bound_m=selfgap,
                   force_norm_N=float(np.linalg.norm(force)),
                   joint_error_rad=float(np.max(abs(q-qref))))
        for i,k in enumerate("xyz"):
            row.update({f"p_{k}_m":p[i],f"ref_{k}_m":ref[i],f"error_{k}_mm":e[i],
                        f"force_{k}_N":force[i],f"q{i+1}_rad":q[i],
                        f"qref{i+1}_rad":qref[i],f"dq{i+1}_rad_s":dq[i],f"tau{i+1}_Nm":tau[i]})
        if log_writer is None:
            log_writer = csv.DictWriter(log_file,fieldnames=row.keys())
            log_writer.writeheader()
        log_writer.writerow(row)
        rows.append(row)
        return row

    def publish(p, quat):
        nonlocal sent
        msg=PoseStamped()
        msg.header.stamp=states["clock"].clock
        msg.header.frame_id="world"
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,p)
        (msg.pose.orientation.x,msg.pose.orientation.y,
         msg.pose.orientation.z,msg.pose.orientation.w)=map(float,quat)
        require(pub.get_subscription_count()>0, "Controller command subscription disappeared")
        require(n.count_publishers(command)==1,"Another Cartesian reference publisher detected")
        pub.publish(msg)
        sent=True

    def next_tick(last, interval):
        while sim[0] is None or sim[0]-last<interval-1e-8:
            spin()
        require(sim[0]-last<=max(.10,4*interval), "Simulation command loop missed timing budget")
        return sim[0]

    try:
        # Services are read only. No controller parameter writes.
        ack_controller()
        keys=["use_external_wrench","desired_wrench_position","desired_wrench_orientation",
              "impedance_mass_position","impedance_damping_position","impedance_stiffness_position",
              "lambda_position","k1_position","k2_position"]
        params=get_params(ns,keys)
        metadata["controller_parameters"]=params
        require(params["use_external_wrench"] is False,"Disable external wrench compensation for M06")
        for k in ("desired_wrench_position","desired_wrench_orientation"):
            val=np.asarray(params[k],float)
            require(val.shape==(3,) and np.isfinite(val).all() and np.max(np.abs(val))<=1e-10,
                    f"{k} must be a zero vector")
        require(np.allclose(params["k2_position"],[5.,5.,5.],rtol=0,atol=1e-8),
                "Expected RIC-R6 k2_position=[5,5,5]")
        live=get_params("/robot_state_publisher",["robot_description"])["robot_description"]
        require(isinstance(live,str),"No live expanded robot_description")
        check_live_model(a.urdf,live,names,home)
        (a.out/"live_robot.urdf").write_text(live)
        metadata["live_urdf_sha256"]=hashlib.sha256(live.encode()).hexdigest()
        print("LIVE MODEL CHECK PASS: only initial-value tags/formatting may differ")
        print("Controller parameters:",json.dumps(params))
        # Wait for genuine fresh telemetry, then require a stable home dwell.
        deadline=time.monotonic()+a.wall_startup_s
        while not all(fresh(k) for k in ("p","joint","condition","tau","force")):
            require(time.monotonic()<deadline, "Timed out waiting for all feedback")
            spin()
        require(n.count_publishers(command)==0,"Stop every existing Cartesian reference publisher")
        start_dwell=sim[0]
        last=sim[0]-.05
        while sim[0]-start_dwell<.5:
            last=next_tick(last,.05)
            p,q,dq,tau,force,cond,kc,world,selfgap=snapshot()
            require(np.max(abs(q-home))<=.001 and np.linalg.norm(p-home_p)<=.001 and
                    np.max(abs(dq))<=.01, "Robot not holding the screened home (1 mm / 0.001 rad)")
        metadata["home_check"]={"expected_q_rad":home.tolist(),"measured_q_rad":q.tolist(),
                                "expected_tcp_m":home_p.tolist(),"measured_tcp_m":p.tolist(),
                                "tcp_error_mm":float(np.linalg.norm(p-home_p)*1000),
                                "condition":cond,"force_N":force.tolist(),
                                "world_sep_bound_m":world,"self_sep_bound_m":selfgap}
        print("LIVE PREFLIGHT PASS: stable home, safe sampled geometry, zero desired wrench")
        print(json.dumps(metadata["home_check"],indent=2))
        if not a.execute:
            result="PREFLIGHT_PASS"
            reason="No command publisher created; no trajectory sent"
        else:
            pub=n.create_publisher(PoseStamped,command,10)
            deadline=time.monotonic()+30
            while pub.get_subscription_count()==0 or n.count_publishers(command)==0:
                require(time.monotonic()<deadline,"No controller reference subscriber")
                spin()
            log_file=state_log.open("w",newline="")
            started=sim[0]
            interval=1/a.hz
            for stage in STAGES:
                d=data[stage]
                print(f"START {stage.upper()} ({d['duration_s']:.2f} sim s)",flush=True)
                stage_start=sim[0]
                last=stage_start-interval
                last_report=-1.
                while True:
                    last=next_tick(last,interval)
                    plan_t=min(d["t"][-1],max(0.,(sim[0]-stage_start)/d["time_scale"]))
                    qref,pref,quat=target(robot,d,plan_t)
                    pose=snapshot()
                    row=log(stage,plan_t,pose,qref,pref)
                    require(row["error_mm"]<=a.error_guard_mm,
                            f"Cartesian tracking error {row['error_mm']:.2f} mm")
                    require(row["joint_error_rad"]<=a.joint_guard_rad,
                            f"Joint branch tracking error {row['joint_error_rad']:.4f} rad")
                    publish(pref,quat)
                    if plan_t-last_report>=1:
                        print(f"{stage} {plan_t*d['time_scale']:.2f}/{d['duration_s']:.2f} sim s: "
                              f"e={row['error_mm']:.3f}mm, cond={row['condition']:.2f}, "
                              f"F={row['force_norm_N']:.2f}N",flush=True)
                        last_report=plan_t
                        log_file.flush()
                    if plan_t>=d["t"][-1]-1e-9: break
                # Settle on the exact screened endpoint before the next stage.
                settle_start=sim[0]
                in_tol=None
                while True:
                    last=next_tick(last,interval)
                    pose=snapshot()
                    row=log(stage+"_settle",float(d["t"][-1]),pose,qref,pref)
                    require(row["error_mm"]<=a.error_guard_mm and row["joint_error_rad"]<=a.joint_guard_rad,
                            f"{stage}: tracking guard during settle")
                    publish(pref,quat)
                    if row["error_mm"]<=1 and row["joint_error_rad"]<=.005 and np.max(abs(pose[2]))<=.01:
                        if in_tol is None:in_tol=sim[0]
                        if sim[0]-in_tol>=.5:break
                    else:in_tol=None
                    require(sim[0]-settle_start<=a.settle_timeout_s,f"{stage}: endpoint did not settle")
                print(f"COMPLETE {stage.upper()}: {row['error_mm']:.3f} mm",flush=True)
            result="PASS"
            reason="All three free-space stages completed and endpoint settled"
    except KeyboardInterrupt:
        reason="Interrupted by operator"
    except Exception as exc:
        reason=str(exc)
    finally:
        if log_file is not None:log_file.close()
        if pub is not None:n.destroy_publisher(pub)
        metadata.update(result=result,reason=reason,commands_sent=sent,samples=len(rows),
                        warning="No automatic stop/rollback; effort controller may hold last reference. Simulation only.")
        if rows:
            e=np.array([r["error_mm"] for r in rows])
            metadata.update(rms_error_mm=float(np.sqrt(np.mean(e*e))),max_error_mm=float(e.max()),
                            final_error_mm=float(e[-1]),max_condition=max(r["condition"] for r in rows),
                            peak_force_N=max(r["force_norm_N"] for r in rows),
                            peak_abs_torque_Nm=[max(abs(r[f"tau{i}_Nm"]) for r in rows) for i in range(1,4)])
        (a.out/"m06_summary.json").write_text(json.dumps(metadata,indent=2,allow_nan=False)+"\n")
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    print(f"{result}: {reason}")
    if sent and result!="PASS":
        print("ABORT: no more targets. Stop/pause Gazebo if needed; controller may hold last target.",file=sys.stderr)
    if a.plot and rows:plot_results(state_log)
    return 0 if result in ("PASS","PREFLIGHT_PASS") else 1


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--plan-dir",type=Path,default=Path("results/approach_plan_m1"))
    ap.add_argument("--urdf",type=Path,default=Path("results/model/robot.urdf"))
    ap.add_argument("--sdf",type=Path,default=Path("../../worlds/smm_interaction_massage_test.sdf"))
    ap.add_argument("--out",type=Path,required=True)
    ap.add_argument("--execute",action="store_true",help="Explicitly enable free-space motion")
    ap.add_argument("--offline-only",action="store_true",help="Validate files only, no ROS")
    timing=ap.add_mutually_exclusive_group()
    timing.add_argument("--time-scale",type=float,default=1.,
                        help="Positive uniform scale; all retimed joint speeds are checked")
    timing.add_argument("--stage-durations",type=float,nargs=3,metavar=("APPROACH","HOVER","RETURN"),
                        help="Explicit stage durations in simulation seconds; checks retimed joint speeds")
    ap.add_argument("--hz",type=float,default=50.,help="Reference and measured guard checks per sim second")
    ap.add_argument("--condition-limit",type=float,default=100.)
    ap.add_argument("--error-guard-mm",type=float,default=5.)
    ap.add_argument("--joint-guard-rad",type=float,default=.03)
    ap.add_argument("--force-guard-N",type=float,default=5.)
    ap.add_argument("--world-guard-m",type=float,default=.003)
    ap.add_argument("--self-guard-m",type=float,default=.001)
    ap.add_argument("--feedback-timeout-s",type=float,default=.5)
    ap.add_argument("--wall-stall-s",type=float,default=30.)
    ap.add_argument("--wall-startup-s",type=float,default=90.)
    ap.add_argument("--settle-timeout-s",type=float,default=10.)
    ap.add_argument("--plot",action="store_true")
    a=ap.parse_args()
    require(not (a.execute and a.offline_only),"Choose offline-only or live execute")
    vals=[a.time_scale,a.hz,a.condition_limit,a.error_guard_mm,a.joint_guard_rad,a.force_guard_N,
          a.world_guard_m,a.self_guard_m,a.feedback_timeout_s,a.wall_stall_s,a.wall_startup_s,a.settle_timeout_s]
    require(np.isfinite(vals).all() and min(vals)>0 and 10<=a.hz<=100
            and 1<a.condition_limit<=100 and a.error_guard_mm<=5 and a.joint_guard_rad<=.03
            and a.force_guard_N<=5 and a.world_guard_m>=.003 and a.self_guard_m>=.001,
            "Invalid/loosened runtime guards or time scale")
    plan=load_plan(a)
    configure_timing(a,plan[1],plan[3])
    if a.offline_only:return 0
    return run(a,plan)


if __name__=="__main__":
    try:sys.exit(main())
    except KeyboardInterrupt:sys.exit(130)
    except Exception as exc:
        print(f"ERROR: {exc}",file=sys.stderr)
        sys.exit(1)
