#!/usr/bin/env python3
"""Read-only SMM joint-effort diagnostic; run alongside the simulation.

Commanded effort is post-controller-limit torque, not independently measured
actuator torque. /joint_states.effort is hardware/simulator feedback if supplied.
All traces use reception ROS time (simulation time by default), not synchronized
measurement timestamps. One figure only; measured effort and gravity are shown
by default. Use --show-command to overlay the post-limit controller command.
An optional pre-clamp topic can be overlaid in the same figure.
"""
import argparse
import csv
import math
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

DEFAULT_JOINTS = [
    'base_plate__base_link',
    'active_module_a_1__active_module_b_1',
    'active_module_a_2__active_module_b_2',
]


def ordered_efforts(msg, joints):
    if len(msg.name) != len(msg.effort) or len(set(msg.name)) != len(msg.name):
        return None
    by_name = dict(zip(msg.name, msg.effort))
    if any(j not in by_name for j in joints):
        return None
    values = tuple(float(by_name[j]) for j in joints)
    return values if all(math.isfinite(x) for x in values) else None


class TorqueMonitor(Node):
    def __init__(self, args):
        super().__init__('joint_torque_calibration_plot', parameter_overrides=[
            Parameter('use_sim_time', value=not args.wall_time)])
        self.args = args
        self.origin = None
        self.last_time = None
        self.history = {k: deque(maxlen=200000) for k in ('command', 'feedback', 'gravity', 'preclamp')}
        self.last_received = {}
        self.warned = set()
        self.count = 0
        self.saturated = np.zeros(len(args.joints), dtype=int)
        self.peak = np.zeros(len(args.joints))
        self.subs = []
        prefix = args.controller.rstrip('/')
        topics = {'command': prefix + '/commanded_torque',
                  'feedback': args.joint_states_topic,
                  'gravity': prefix + '/gravity_torque'}
        if args.preclamp_topic:
            topics['preclamp'] = args.preclamp_topic
        self.topics = topics
        self.csv_file = None
        if args.output:
            path = Path(args.output).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = path.open('w', newline='')
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow(['ros_time_s', 'elapsed_s', 'source', *args.joints])
        for key, topic in topics.items():
            self.subs.append(self.create_subscription(JointState, topic,
                lambda msg, k=key: self.receive(k, msg), qos_profile_sensor_data))
            self.get_logger().info(f'{key}: {topic}')

    def receive(self, key, msg):
        values = ordered_efforts(msg, self.args.joints)
        if values is None:
            if key not in self.warned:
                self.get_logger().warning(f'{key}: missing/invalid effort or joint names; ignoring sample')
                self.warned.add(key)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.args.wall_time and now <= 0:
            return
        if self.last_time is not None and now < self.last_time:
            self.get_logger().warning('ROS clock reset: clearing plots and counters')
            for rows in self.history.values():
                rows.clear()
            self.last_received.clear()
            self.origin = None
            self.count = 0
            self.saturated.fill(0)
            self.peak.fill(0)
        self.last_time = now
        if self.origin is None:
            self.origin = now
        elapsed = now - self.origin
        self.history[key].append((elapsed, *values))
        self.last_received[key] = time.monotonic()
        if key == 'command':
            absolute = np.abs(values)
            self.count += 1
            self.peak = np.maximum(self.peak, absolute)
            self.saturated += absolute >= np.asarray(self.args.limits) * self.args.near_limit_fraction
        if self.csv_file:
            self.writer.writerow([f'{now:.9f}', f'{elapsed:.9f}', key, *values])

    def close(self):
        if self.csv_file:
            self.csv_file.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--window', type=float, default=30.0, help='visible seconds of ROS time')
    p.add_argument('--limits', nargs='+', type=float, default=[80., 55., 55.])
    p.add_argument('--joints', nargs='+', default=DEFAULT_JOINTS)
    p.add_argument('--controller', default='/smm_cartesian_controller')
    p.add_argument('--joint-states-topic', default='/joint_states')
    p.add_argument('--show-command', action='store_true', help='overlay post-limit controller command (hidden by default)')
    p.add_argument('--preclamp-topic', default='', help='optional JointState effort topic; overlay in same figure')
    p.add_argument('--near-limit-fraction', type=float, default=.98)
    p.add_argument('--output', default='', help='optional CSV filename (all received samples)')
    p.add_argument('--wall-time', action='store_true', help='disable simulation time')
    a = p.parse_args()
    if len(a.joints) != len(a.limits) or len(set(a.joints)) != len(a.joints):
        p.error('provide one effort limit per unique joint name')
    if not math.isfinite(a.window) or a.window <= 0 or any(not math.isfinite(l) or l <= 0 for l in a.limits):
        p.error('window and limits must be finite and positive')
    if not 0 < a.near_limit_fraction <= 1:
        p.error('near-limit-fraction must be in (0, 1]')
    rclpy.init(args=[])
    node = TorqueMonitor(a)
    fig, axes = plt.subplots(len(a.joints), 1, sharex=True, squeeze=False,
                             figsize=(12, max(4, 2.7*len(a.joints))))
    axes = axes[:, 0]
    styles = {'command': ('Controller command (post-limit)', 'C0', '-'),
              'feedback': ('Joint effort feedback (if available)', 'C1', '--'),
              'gravity': ('Model gravity torque', 'C2', ':'),
              'preclamp': ('Before clamp', 'C3', '-.')}
    plot_keys = ['feedback', 'gravity']
    if a.show_command:
        plot_keys.insert(0, 'command')
    if a.preclamp_topic:
        plot_keys.append('preclamp')
    plt.show(block=False)
    last_draw = 0.0
    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            # Process several callbacks per graphics refresh, without blocking GUI.
            rclpy.spin_once(node, timeout_sec=.01)
            for _ in range(24):
                rclpy.spin_once(node, timeout_sec=0.0)
            if time.monotonic() - last_draw < .25:
                plt.pause(.001)
                continue
            last_draw = time.monotonic()
            now = node.get_clock().now().nanoseconds * 1e-9
            elapsed = max(0., now-node.origin) if node.origin is not None else 0.
            left = max(0., elapsed-a.window)
            right = max(a.window, elapsed)
            visible = {}
            for key, rows in node.history.items():
                while rows and rows[0][0] < left:
                    rows.popleft()
                if rows:
                    visible[key] = np.asarray(rows, dtype=float)
            stale = [k for k in node.topics if k not in node.last_received or time.monotonic()-node.last_received[k] > 3.]
            fig.suptitle('SMM joint torque calibration | ' + ('Waiting/stale: '+', '.join(stale) if stale else 'Receiving data'))
            for i, ax in enumerate(axes):
                ax.clear()
                limit = a.limits[i]
                pct = 100.*node.saturated[i]/node.count if node.count else 0.
                ax.set_title(f'J{i+1}: {a.joints[i]}' + (f' | peak command {node.peak[i]:.2f} Nm | near limit {pct:.1f}% of received samples' if a.show_command else ''), loc='left', fontsize=10)
                for key in plot_keys:
                    if key in visible:
                        d = visible[key]
                        label, color, ls = styles[key]
                        ax.plot(d[:,0], d[:,i+1], label=label, color=color, ls=ls, lw=1.3)
                if not any(k in visible for k in plot_keys):
                    ax.text(.5, .5, 'Waiting for selected effort sources; use --show-command if feedback is unavailable', transform=ax.transAxes, ha='center', va='center', fontsize=8, wrap=True)
                ax.axhline(limit, color='C3', ls='--', label=f'±{limit:g} Nm limit')
                ax.axhline(-limit, color='C3', ls='--')
                ax.axhline(0., color='0.5', lw=.6)
                ax.set(ylabel='Torque [Nm]', xlim=(left,right))
                ax.grid(alpha=.25)
                ax.legend(loc='upper right', fontsize=8, ncol=2)
                if a.preclamp_topic:
                    ax.set_yscale('symlog', linthresh=1.0)
            xlabel = 'Elapsed ROS receipt time [s]' if a.wall_time else 'Elapsed simulation receipt time [s]'
            axes[-1].set_xlabel(xlabel)
            fig.tight_layout(rect=(0,0,1,.95)); fig.canvas.draw_idle()
            if node.csv_file: node.csv_file.flush()
            plt.pause(.01)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'Received command samples: {node.count}')
        for i,j in enumerate(a.joints):
            pct = 100.*node.saturated[i]/node.count if node.count else float('nan')
            print(f'{j}: peak={node.peak[i]:.3f} Nm, near-limit={pct:.2f}% of received samples')
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        plt.close('all')

if __name__ == '__main__':
    main()
