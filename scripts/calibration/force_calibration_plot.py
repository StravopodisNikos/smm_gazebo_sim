#!/usr/bin/env python3
"""Live SMM force calibration monitor (read-only ROS 2 diagnostic).

Plots raw sensor force, controller-ready world force, change relative to a
manually captured unloaded baseline, and optional TCP position change.
Press B when the robot is stationary and unloaded; press R to clear baseline.
No force commands, TF changes, tare changes or controller parameter writes.
Time axes use message header stamps, not callback arrival times.
"""

import argparse
from collections import deque
import math
import threading
import time

import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, WrenchStamped

RAW_TOPIC = '/smm/k3d40_force_sensor_sim/raw_wrench'
WORLD_TOPIC = '/smm_cartesian_controller/external_wrench'
POSE_TOPIC = '/smm_cartesian_controller/current_cartesian_state'


def stamp_seconds(msg):
    s = msg.header.stamp
    return s.sec + s.nanosec * 1e-9


def magnitude(v):
    return math.sqrt(sum(x * x for x in v))


def force_values(msg):
    f = msg.wrench.force
    return (float(f.x), float(f.y), float(f.z))


class ForceMonitor(Node):
    def __init__(self, args):
        super().__init__('smm_force_calibration_plot')
        self.lock = threading.Lock()
        self.data = {name: deque(maxlen=50000) for name in ('raw', 'world', 'pose')}
        self.subs = [
            self.create_subscription(WrenchStamped, args.raw_topic,
                lambda msg: self.add('raw', msg, force_values(msg)), qos_profile_sensor_data),
            self.create_subscription(WrenchStamped, args.world_topic,
                lambda msg: self.add('world', msg, force_values(msg)), qos_profile_sensor_data),
        ]
        if not args.no_pose:
            self.subs.append(self.create_subscription(PoseStamped, args.pose_topic,
                self.pose_callback, qos_profile_sensor_data))
        self.origin = None

    def pose_callback(self, msg):
        p = msg.pose.position
        self.add('pose', msg, (float(p.x), float(p.y), float(p.z)))

    def add(self, name, msg, values):
        if not all(math.isfinite(x) for x in values):
            return
        t = stamp_seconds(msg)
        with self.lock:
            if self.origin is None:
                self.origin = t
            self.data[name].append((t - self.origin, *values))

    def snapshot(self):
        with self.lock:
            return {key: list(value) for key, value in self.data.items()}


def recent_mean(rows, seconds=1.0):
    if len(rows) < 2:
        return None
    end = rows[-1][0]
    recent = [row for row in rows if end - seconds <= row[0] <= end]
    if len(recent) < 2 or recent[-1][0] - recent[0][0] < 0.5 * seconds:
        return None
    return tuple(sum(r[i] for r in recent) / len(recent) for i in (1, 2, 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw-topic', default=RAW_TOPIC)
    parser.add_argument('--world-topic', default=WORLD_TOPIC)
    parser.add_argument('--pose-topic', default=POSE_TOPIC)
    parser.add_argument('--no-pose', action='store_true')
    parser.add_argument('--window', type=float, default=20.0,
                        help='Visible window in message/simulation seconds')
    args = parser.parse_args()
    if args.window <= 0:
        parser.error('--window must be positive')

    rclpy.init(args=[])
    node = ForceMonitor(args)
    stop = threading.Event()

    def spin():
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

    worker = threading.Thread(target=spin, daemon=True)
    worker.start()
    baseline = None
    baseline_time = None
    pose_origin = None
    n_axes = 3 if args.no_pose else 4
    fig, axes = plt.subplots(n_axes, 1, sharex=True, figsize=(11, 3*n_axes))
    fig.suptitle('SMM force calibration — B: capture unloaded baseline | R: reset')
    specs = [
        ('Raw K3D40 sensor channels', 'Force [N]', ('Fx raw', 'Fy raw', 'Fz raw', '|F|')),
        ('Controller input — world frame', 'Force [N]', ('Fx world', 'Fy world', 'Fz world', '|F|')),
        ('World force minus captured baseline', 'Force change [N]', ('ΔFx', 'ΔFy', 'ΔFz', '|ΔF|')),
    ]
    if not args.no_pose:
        specs.append(('TCP position change from first received pose', 'Displacement [mm]', ('ΔX', 'ΔY', 'ΔZ', '|Δp|')))
    lines = []
    markers = []
    for ax, (title, ylabel, labels) in zip(axes, specs):
        ax.set_title(title, loc='left')
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.25)
        ax.axhline(0, linewidth=0.6, alpha=0.5)
        lines.append([ax.plot([], [], label=label, linestyle='--' if i == 3 else '-')[0]
                      for i, label in enumerate(labels)])
        ax.legend(loc='upper right', ncol=4, fontsize=8)
        markers.append(ax.axvline(0, linestyle=':', alpha=0.7, visible=False))
    axes[-1].set_xlabel('Message time relative to first sample [s]')
    status = fig.text(0.01, 0.01, 'Waiting for messages... ', fontsize=9)
    fig.tight_layout(rect=(0, 0.035, 1, 0.965))

    def key(event):
        nonlocal baseline, baseline_time
        if event.key in ('b', 'B'):
            rows = node.snapshot()['world']
            candidate = recent_mean(rows)
            if candidate is None:
                print('Baseline not captured: need at least 0.5 s of recent world-force data.')
                return
            baseline = candidate
            baseline_time = rows[-1][0]
            print('Captured plot-only world-force baseline [N]:', baseline)
        elif event.key in ('r', 'R'):
            baseline = None
            baseline_time = None
            print('Plot baseline cleared.')

    fig.canvas.mpl_connect('key_press_event', key)

    def draw_rows(i, rows, end, subtract=None, scale=1.0, earliest=None):
        selected = [r for r in rows if end-args.window <= r[0] <= end
                    and (earliest is None or r[0] >= earliest)]
        x = [r[0] for r in selected]
        vecs = [tuple((r[j+1] - (subtract[j] if subtract is not None else 0.0))*scale
                      for j in range(3)) for r in selected]
        for j in range(3):
            lines[i][j].set_data(x, [v[j] for v in vecs])
        lines[i][3].set_data(x, [magnitude(v) for v in vecs])
        axes[i].relim()
        axes[i].autoscale_view(scalex=False, scaley=True)

    try:
        plt.show(block=False)
        while rclpy.ok() and plt.fignum_exists(fig.number):
            data = node.snapshot()
            if pose_origin is None and data['pose']:
                pose_origin = data['pose'][0][1:]
            stamps = [rows[-1][0] for rows in data.values() if rows]
            end = max(stamps, default=0.0)
            draw_rows(0, data['raw'], end)
            draw_rows(1, data['world'], end)
            draw_rows(2, data['world'] if baseline is not None else [], end,
                      subtract=baseline, earliest=baseline_time)
            if not args.no_pose:
                draw_rows(3, data['pose'], end, subtract=pose_origin, scale=1000.0)
            axes[-1].set_xlim(max(0.0, end-args.window), max(args.window, end))
            for marker in markers:
                marker.set_visible(baseline_time is not None)
                if baseline_time is not None:
                    marker.set_xdata([baseline_time, baseline_time])
            def latest(name):
                rows = data[name]
                if not rows:
                    return 'waiting'
                v = rows[-1][1:]
                return f'|F|={magnitude(v):.3f} N (t={rows[-1][0]:.2f}s)'
            baseline_text = 'none — press B unloaded' if baseline is None else str(tuple(round(v,3) for v in baseline))
            status.set_text(f'Raw: {latest("raw")} | World: {latest("world")} | Baseline: {baseline_text}')
            fig.canvas.draw_idle()
            plt.pause(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        plt.close(fig)


if __name__ == '__main__':
    main()
