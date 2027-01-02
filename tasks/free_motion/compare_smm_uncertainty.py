#!/usr/bin/env python3
"""Compare a verified OFF/ON uncertainty pair. N-DOF joint-space analysis.

Current input adapter: rectangle_summary.json, rectangle_plan.csv,
rectangle_tracking.csv, uncertainty/disturbance.csv and optional diagnostics.
Uses no ROS or pandas. Requires numpy, matplotlib and the installed pair checker.
Time-integrated quantities are estimates from logged samples, not motor energy.
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LABELS = ("RIDOSC* OFF", "RIDOSC* ON")
COLORS = ("#226aab", "#e27b22")
TRAP = getattr(np, "trapezoid", None) or np.trapz


def require(ok, message):
    if not ok:
        raise ValueError(message)


def table(file):
    with file.open(newline="") as stream:
        r = csv.DictReader(stream)
        require(r.fieldnames and len(set(r.fieldnames)) == len(r.fieldnames),
                f"Invalid or duplicate header: {file}")
        rows = list(r)
    require(len(rows) >= 2, f"Insufficient samples: {file}")
    return {k: [r[k] for r in rows] for k in rows[0]}


def vector(data, key):
    a = np.asarray(data[key], dtype=float)
    require(np.isfinite(a).all(), f"Nonfinite values: {key}")
    return a


def matrix(data, columns):
    return np.column_stack([vector(data, k) for k in columns])


def timestamp(data, key):
    t = vector(data, key)
    require(np.all(np.diff(t) > 0), f"Nonmonotonic timestamps in {key}")
    return t


def interp(t, values, grid):
    values = np.asarray(values)
    if values.ndim == 1:
        return np.interp(grid, t, values)
    return np.column_stack([np.interp(grid, t, values[:, j])
                            for j in range(values.shape[1])])


def clip(t, v, lo, hi):
    """Use samples at native timestamps plus interpolated interval endpoints."""
    require(lo >= t[0] - 1e-10 and hi <= t[-1] + 1e-10 and hi > lo,
            "Requested interval not covered by log")
    grid = np.r_[lo, t[(t > lo) & (t < hi)], hi]
    return grid, interp(t, v, grid)


def integral(t, v):
    return TRAP(v, x=t, axis=0)


def load_run(folder):
    meta = json.loads((folder / "rectangle_summary.json").read_text())
    require(meta["result"] == "PASS", f"{folder.name}: result={meta['result']}; "
            "full-task comparison requires two successful runs")
    names = meta["joint_names"]
    require(isinstance(names, list) and names and len(set(names)) == len(names),
            "Invalid active joint names")
    n = len(names)
    joints = range(1, n + 1)
    unc = meta["uncertainty"]
    require(unc["joint_names"] == names and unc["dof"] == n, "Uncertainty joint order mismatch")
    d = table(folder / "rectangle_tracking.csv")
    t = timestamp(d, "elapsed_sim_s")
    plan = table(folder / "rectangle_plan.csv")
    tp = timestamp(plan, "time_s")
    T = float(unc["duration_s"])
    require(abs(tp[-1] - T) < 1e-6 and abs(tp[0]) < 1e-8, "Plan duration mismatch")

    disturbance = table(folder / "uncertainty/disturbance.csv")
    td = timestamp(disturbance, "task_time_s")
    require(td[0] >= -1e-8 and td[0] <= .021 and abs(td[-1]-T) <= .021,
            "Disturbance log does not cover planned task")
    run = dict(folder=folder, meta=meta, names=names, n=n, t=t, T=T,
               stage=np.array(d["stage"]), plan_t=tp, plan_stage=plan["stage"],
               ref_plan=matrix(plan, [f"{k}_m" for k in "xyz"]),
               q_plan=matrix(plan, [f"q{j}_rad" for j in joints]),
               q=matrix(d, [f"q{j}_rad" for j in joints]),
               qref=matrix(d, [f"qref{j}_rad" for j in joints]),
               qdot=matrix(d, [f"dq{j}_rad_s" for j in joints]),
               tau=matrix(d, [f"tau{j}_Nm" for j in joints]),
               pos=matrix(d, [f"{k}_m" for k in "xyz"]),
               ref=matrix(d, [f"ref_{k}_m" for k in "xyz"]),
               error=vector(d, "error_mm"), cond=vector(d, "condition"),
               td=td, dist=matrix(disturbance, [f"disturbance_j{j}_Nm" for j in joints]))
    if all(k in plan for k in ("qx", "qy", "qz", "qw")):
        run["orientation_plan"] = matrix(plan, ["qx", "qy", "qz", "qw"])
    # These are task components, not joint torques. Keep their labels rather
    # than assuming three axes or mixing linear and angular units in a norm.
    for prefix in ("rho_", "adaptive_wrench_"):
        keys = [k for k in d if k.startswith(prefix)]
        if keys:
            run[prefix] = {k[len(prefix):]: vector(d, k) for k in keys}
    return run


def segments(run):
    times, stages = run["plan_t"], run["plan_stage"]
    starts = [0] + [i for i in range(1, len(stages)) if stages[i] != stages[i-1]]
    ends = starts[1:] + [len(times)-1]
    return [(stages[i], float(times[i]), float(times[j]))
            for i, j in zip(starts, ends) if times[j] > times[i]]


def scalar_metrics(run, lo, hi, dt):
    t, e = clip(run["t"], run["error"], lo, hi)
    _, q = clip(run["t"], run["q"] - run["qref"], lo, hi)
    _, tau = clip(run["t"], run["tau"], lo, hi)
    # Integrate the sampled product, not the product of arbitrarily matched
    # command/velocity row indices from different experiments.
    _, power = clip(run["t"], run["tau"] * run["qdot"], lo, hi)
    duration = hi-lo
    grid = np.r_[np.arange(lo, hi, dt), hi]
    tv = np.sum(np.abs(np.diff(interp(t, tau, grid), axis=0)), axis=0)
    joint = {
        "joint_rmse_rad": np.sqrt(integral(t, q*q)/duration),
        "joint_peak_error_rad": np.max(np.abs(q), axis=0),
        "torque_RMS_Nm": np.sqrt(integral(t, tau*tau)/duration),
        "torque_peak_abs_Nm": np.max(np.abs(tau), axis=0),
        "squared_effort_Nm2_s": integral(t, tau*tau),
        "positive_work_J": integral(t, np.maximum(power, 0.)),
        "negative_work_magnitude_J": integral(t, np.maximum(-power, 0.)),
        "absolute_work_J": integral(t, np.abs(power)),
        "net_work_J": integral(t, power),
        "torque_total_variation_Nm": tv,
    }
    scalar = {
        "TCP_RMSE_mm": float(np.sqrt(integral(t, e*e)/duration)),
        "TCP_mean_error_mm": float(integral(t, e)/duration),
        "TCP_peak_error_mm": float(np.max(e)),
        "joint_peak_error_rad": float(np.max(np.abs(q))),
        "total_squared_effort_Nm2_s": float(np.sum(joint["squared_effort_Nm2_s"])),
        "total_positive_work_J": float(np.sum(joint["positive_work_J"])),
        "total_negative_work_magnitude_J": float(np.sum(joint["negative_work_magnitude_J"])),
        "total_absolute_work_J": float(np.sum(joint["absolute_work_J"])),
        "total_net_work_J": float(np.sum(joint["net_work_J"])),
    }
    return scalar, joint


def compare_csv(path, rows):
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "scope",
            "metric",
            "RIDOSC_STAR_OFF",
            "RIDOSC_STAR_ON",
            "ON_minus_OFF_percent"
        ])
        for scope, metric, x, y in rows:
            pct = (y-x)/abs(x)*100 if abs(x) > 1e-12 else ""
            w.writerow([scope, metric, f"{x:.12g}", f"{y:.12g}",
                        f"{pct:.6g}" if pct != "" else ""])


def save(fig, path):
    fig.tight_layout()
    for ext in (".pdf", ".png"):
        fig.savefig(path.with_suffix(ext), dpi=180, bbox_inches="tight")
    plt.close(fig)


def series(ax, run, field, lo, hi, index=None, label=None, color=None):
    v = run[field]
    if index is not None:
        v = v[:, index]
    t, y = clip(run["t"], v, lo, hi)
    ax.plot(t, y, label=label, color=color, lw=1.1)


def decorate(ax, segs, lo, hi):
    for _, start, _ in segs[1:]:
        if lo < start < hi:
            ax.axvline(start, ls=":", lw=.75, color="0.55")
    ax.grid(alpha=.22)
    ax.set_xlim(lo, hi)


def plot_diagnostics(runs, out, segs, lo, hi):
    for prefix, title in (("rho_", "Adaptive gain rho (task components)"),
                          ("adaptive_wrench_", "Adaptive task-space wrench (not joint torque)")):
        if not all(prefix in r for r in runs):
            continue
        keys = list(runs[0][prefix])
        if set(keys) != set(runs[1][prefix]):
            print(f"Skipping {prefix}: diagnostic channel mismatch")
            continue
        fig, axs = plt.subplots(len(keys), 1, figsize=(11, max(3, 2.0*len(keys))),
                                sharex=True, squeeze=False)
        for ax, k in zip(axs[:, 0], keys):
            for run, label, col in zip(runs, LABELS, COLORS):
                t, y = clip(run["t"], run[prefix][k], lo, hi)
                ax.plot(t, y, label=label, color=col, lw=1)
            ax.set_ylabel(k)
            decorate(ax, segs, lo, hi)
        axs[0, 0].legend()
        axs[-1, 0].set_xlabel("Task simulation time [s]")
        fig.suptitle(title)
        save(fig, out / ("06_adaptive_gain" if prefix == "rho_" else "07_adaptive_wrench"))


def plot_results(runs, out, segs, lo, hi, joint_metrics):
    n = runs[0]["n"]
    fig, axs = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for r, label, col in zip(runs, LABELS, COLORS):
        series(axs[0], r, "error", lo, hi, label=label, color=col)
        series(axs[1], r, "cond", lo, hi, label=label, color=col)
    axs[0].set_ylabel("TCP error [mm]")
    axs[1].set_ylabel("Jacobian condition")
    axs[1].set_xlabel("Task simulation time [s]")
    for ax in axs:
        decorate(ax, segs, lo, hi)
    axs[0].legend()
    save(fig, out/"01_tracking")

    # XY is the existing rectangle task; the time series above uses 3-D error.
    # This visualization is independent of N, not a general pose-task adapter.
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(1e3*runs[0]["ref_plan"][:, 0], 1e3*runs[0]["ref_plan"][:, 1],
            "k--", lw=1, label="OFF screened reference")
    for r, label, col in zip(runs, LABELS, COLORS):
        _, pos = clip(r["t"], r["pos"], lo, hi)
        ax.plot(1e3*pos[:, 0], 1e3*pos[:, 1], color=col, label=label, lw=1)
    ax.set(xlabel="World X [mm]", ylabel="World Y [mm]", aspect="equal")
    ax.legend()
    ax.grid(alpha=.22)
    save(fig, out/"02_xy_path")

    fig, axs = plt.subplots(n, 2, figsize=(13, max(3, 2.35*n)),
                            sharex=True, squeeze=False)
    for j in range(n):
        for r, label, col in zip(runs, LABELS, COLORS):
            ax = axs[j, 0]
            series(ax, r, "tau", lo, hi, j, label, col)
            ax = axs[j, 1]
            ax.plot(r["td"], r["dist"][:, j], color=col, lw=.9,
                    alpha=.85, label=label)
        axs[j, 0].set_ylabel(f"J{j+1} [Nm]")
        for ax in axs[j]:
            decorate(ax, segs, lo, hi)
    axs[0, 0].set_title("Commanded effort")
    axs[0, 1].set_title("Injected disturbance (Gazebo log)")
    for ax in axs[0]:
        ax.legend()
    for ax in axs[-1]:
        ax.set_xlabel("Task simulation time [s]")
    save(fig, out/"03_torque_and_disturbance")

    fig, axs = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for r, label, col in zip(runs, LABELS, COLORS):
        power = r["tau"]*r["qdot"]
        t, p = clip(r["t"], power, lo, hi)
        net = np.sum(p, axis=1)
        abs_p = np.sum(np.abs(p), axis=1)
        work = np.r_[0., np.cumsum(.5*(abs_p[1:]+abs_p[:-1])*np.diff(t))]
        axs[0].plot(t, net, color=col, label=label)
        axs[1].plot(t, work, color=col, label=label)
    axs[0].set_ylabel("Net commanded power [W]")
    axs[1].set_ylabel("Cumulative absolute work [J]")
    axs[1].set_xlabel("Task simulation time [s]")
    axs[0].legend()
    for ax in axs:
        decorate(ax, segs, lo, hi)
    save(fig, out/"04_mechanical_work")

    fig, axs = plt.subplots(2, 2, figsize=(12, 7))
    x = np.arange(n)
    for ax, key, title in zip(axs.flat,
        ("torque_RMS_Nm", "torque_peak_abs_Nm", "absolute_work_J", "torque_total_variation_Nm"),
        ("RMS effort [Nm]", "Peak effort [Nm]", "Absolute work [J]",
         "Torque variation on common sampled grid [Nm]")):
        for i, (m, label, col) in enumerate(zip(joint_metrics, LABELS, COLORS)):
            ax.bar(x + (i-.5)*.37, m[key], width=.37, label=label, color=col)
        ax.set_xticks(x, [f"J{i+1}" for i in range(n)])
        ax.set_title(title)
        ax.grid(axis="y", alpha=.2)
    axs[0, 0].legend()
    save(fig, out/"05_joint_metrics")
    plot_diagnostics(runs, out, segs, lo, hi)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("off", type=Path)
    p.add_argument("on", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--checker", type=Path,
                   default=Path(__file__).resolve().parent/"uncertainty_plugin/check_pair.py")
    p.add_argument("--variation-dt", type=float, default=.02,
                   help="Common sampling interval for torque variation ONLY (seconds)")
    a = p.parse_args()
    require(np.isfinite(a.variation_dt) and a.variation_dt >= .001,
            "Variation interval must be >= 1 ms")
    # Require the supplied system's independent case/trajectory checker first.
    subprocess.run([sys.executable, str(a.checker), str(a.off), str(a.on)], check=True)
    runs = [load_run(a.off), load_run(a.on)]
    r0, r1 = runs
    require(r0["names"] == r1["names"], "Active joint ordering differs")
    require(r0["T"] == r1["T"], "Task durations differ")
    # Supported controller identifiers for RIDOSC* experiments.
    # The historical RAC plugin is retained for archived results.
    supported_plugins = {
        "smm_controllers/CartesianRobustInvDynStarController",
        "smm_controllers/CartesianRobustAdaptiveInvDynController",
    }

    require(
        r0["meta"]["controller"] == r1["meta"]["controller"]
        and r0["meta"]["controller"] in supported_plugins,
        "Comparison requires matching RIDOSC* controller identities"
    )
    require(r0["meta"]["controller_parameters"]["adaptive_enabled"] is False
            and r1["meta"]["controller_parameters"]["adaptive_enabled"] is True,
            "Expected adaptation OFF then ON")
    require(np.array_equal(r0["plan_t"], r1["plan_t"]), "Plan timestamp grids differ")
    dqmax = np.max(np.abs(r0["q_plan"]-r1["q_plan"]), axis=0)
    require(np.max(dqmax) <= .001, "Screened joint reference difference exceeds 0.001 rad")
    if "orientation_plan" in r0 or "orientation_plan" in r1:
        require("orientation_plan" in r0 and "orientation_plan" in r1, "Missing planned orientation")
        q0 = r0["orientation_plan"]
        q1 = r1["orientation_plan"]
        norms0 = np.linalg.norm(q0, axis=1)
        norms1 = np.linalg.norm(q1, axis=1)
        require(np.all(norms0 > 0) and np.all(norms1 > 0), "Invalid orientation quaternion")
        dots = np.sum((q0/norms0[:,None])*(q1/norms1[:,None]), axis=1)
        angle = 2*np.arccos(np.clip(np.abs(dots), 0., 1.))
        require(np.max(angle) <= .003, "Screened orientation difference exceeds 0.003 rad")

    # Exclude final settling and align by actual task-relative simulation time.
    lo = max(0., *(r["t"][0] for r in runs))
    hi = min(r0["T"], *(r["t"][-1] for r in runs))
    require(hi > lo and lo <= .1 and r0["T"]-hi <= .1,
            "Logs do not cover the planned task (within 100 ms endpoint tolerance)")
    segs = segments(r0)
    require(not a.out.exists(), f"Output exists: {a.out}; choose a fresh directory")
    scalar, joint = zip(*(scalar_metrics(r, lo, hi, a.variation_dt) for r in runs))
    rows = [("full_task", k, scalar[0][k], scalar[1][k]) for k in scalar[0]]
    jrows = [(f"J{j+1} ({name})", k, float(joint[0][k][j]), float(joint[1][k][j]))
             for j, name in enumerate(r0["names"]) for k in joint[0]]
    for stage, start, end in segs:
        L, H = max(lo, start), min(hi, end)
        if H <= L:
            continue
        m0, m1 = (scalar_metrics(r, L, H, a.variation_dt)[0] for r in runs)
        rows.extend((stage, k, m0[k], m1[k]) for k in m0)
    a.out.mkdir(parents=True)
    compare_csv(a.out/"comparison_metrics.csv", rows)
    compare_csv(a.out/"joint_metrics.csv", jrows)
    manifest = {
        "off": str(a.off.resolve()), "on": str(a.on.resolve()),
        "joint_names": r0["names"], "dof": r0["n"],
        "nominal_task_duration_s": r0["T"], "comparison_interval_s": [lo, hi],
        "max_planned_joint_delta_rad": dqmax.tolist(),
        "maximum_tracking_log_gap_s": [float(np.max(np.diff(r["t"]))) for r in runs],
        "torque_variation_sample_interval_s": a.variation_dt,
        "work_note": "commanded torque times logged measured velocity; mechanical estimate, not electrical energy",
        "scope": "planned task, including transits if present; final settling excluded",
        "components_note": "no reconstructed joint torque breakdown; only logged adaptive task diagnostics",
    }
    (a.out/"comparison_info.json").write_text(json.dumps(manifest, indent=2)+"\n")
    plot_results(runs, a.out, segs, lo, hi, joint)
    # Stage RMSE plot (all stages present, without assuming four sides).
    stage_rmse = [(stage, x, y) for stage, k, x, y in rows
                  if stage != "full_task" and k == "TCP_RMSE_mm"]
    if stage_rmse:
        fig, ax = plt.subplots(figsize=(max(7., 1.5*len(stage_rmse)), 4.5))
        x = np.arange(len(stage_rmse))
        for i,(label,col) in enumerate(zip(LABELS,COLORS)):
            ax.bar(x+(i-.5)*.37, [r[i+1] for r in stage_rmse],
                   width=.37, label=label, color=col)
        ax.set_xticks(x,[r[0] for r in stage_rmse])
        ax.set_ylabel("Time-weighted TCP RMSE [mm]")
        ax.legend()
        ax.grid(axis="y",alpha=.22)
        save(fig,a.out/"08_stage_rmse")
    print(f"\nN={r0['n']}, common interval: {lo:.6f}–{hi:.6f} s")
    print(f"{'Metric':35s} {'OFF':>12s} {'ON':>12s} {'Change':>12s}")
    for scope, k, x, y in rows:
        if scope == "full_task":
            pct = f"{100*(y-x)/abs(x):+.2f}%" if abs(x)>1e-12 else "n/a"
            print(f"{k:35s} {x:12.6g} {y:12.6g} {pct:>12s}")
    print("Output:", a.out)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as e:
        print("COMPARISON ERROR:", e, file=sys.stderr)
        sys.exit(1)
