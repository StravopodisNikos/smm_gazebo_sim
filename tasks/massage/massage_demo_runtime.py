#!/usr/bin/env python3
"""M10: ordered, rate-limited metrics input and a startup gate for unchanged M09.

Neither mode publishes a robot reference. Only M09, after its own preflight,
can command the simulation. No ROS nodes are started when importing this file.
"""
import argparse
import copy
import csv
import math
import os
from pathlib import Path
import sys
import time

import yaml

JOINT_TOPIC = '/massage/metrics/joint_states'
RAW = {
    'kinematic': '/smm/kinematic_manipulability_ellipsoid_trans_ndof',
    'dynamic': '/smm/dynamic_manipulability_ellipsoid_trans_ndof',
}
DISPLAY = {k: '/massage/metrics/' + k + '_display' for k in RAW}


def active_names(folder):
    obj = yaml.safe_load((Path(folder) / 'active_joint_names.yaml').read_text())
    if isinstance(obj, dict):
        obj = next((obj[k] for k in ('active_joint_names', 'joint_names', 'joints')
                    if k in obj), None)
    if not isinstance(obj, list) or not all(isinstance(s, str) and s for s in obj):
        raise ValueError('Invalid active_joint_names.yaml')
    if len(obj) != 3 or len(set(obj)) != 3:
        raise ValueError('This M09 integration requires three distinct active joints')
    return obj


def ordered(msg, names):
    """JointState arrays must follow the actual current synthesis joint order."""
    if len(set(msg.name)) != len(msg.name):
        raise ValueError('Duplicate joint names in /joint_states')
    index = {name: i for i, name in enumerate(msg.name)}
    ids = [index[n] for n in names]
    q = [float(msg.position[i]) for i in ids]
    dq = [float(msg.velocity[i]) for i in ids]
    if not all(math.isfinite(x) for x in q + dq):
        raise ValueError('Non-finite joint state')
    return q, dq


def stamp(msg):
    s = msg.header.stamp
    return s.sec + s.nanosec * 1e-9


def vec(v):
    return [float(v.x), float(v.y), float(v.z)]


def values(msg):
    axes, center = vec(msg.axes), vec(msg.center)
    quat = vec(msg.orientation) + [float(msg.orientation.w)]
    if not all(math.isfinite(x) for x in axes + center + quat):
        raise ValueError('Non-finite ellipsoid')
    if min(axes) <= 0 or abs(math.hypot(*quat) - 1.) > .01:
        raise ValueError('Invalid ellipsoid semi-axes or quaternion')
    if msg.header.frame_id != 'world':
        raise ValueError('Unexpected metric frame; expected world')
    return axes, center, quat


def relay(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from smm_metrics.msg import ManipulabilityEllipsoid

    names = active_names(a.data_dir)
    rclpy.init(args=[])
    n = Node('massage_metrics_relay')
    pub = n.create_publisher(JointState, JOINT_TOPIC, 10)
    outputs = {k: n.create_publisher(ManipulabilityEllipsoid, topic, 10)
               for k, topic in DISPLAY.items()}
    last = None
    warnings = {}
    scales = {'kinematic': a.kin_scale, 'dynamic': a.dyn_scale}
    log = None
    try:
        log = (a.out / 'm10_manipulability.csv').open('x', newline='')
        writer = csv.writer(log)
        writer.writerow(['metric', 'stamp_sim_s', 'center_x_m', 'center_y_m',
                         'center_z_m', 'axis1', 'axis2', 'axis3',
                         'qx', 'qy', 'qz', 'qw', 'volume_index', 'condition'])

        def warn(key, error):
            now = time.monotonic()
            if now - warnings.get(key, -100.) > 5.:
                n.get_logger().warn(f'{key}: {error}')
                warnings[key] = now

        def joint_cb(msg):
            nonlocal last
            try:
                if n.count_publishers('/joint_states') != 1:
                    raise ValueError('Expected exactly one /joint_states publisher')
                q, dq = ordered(msg, names)
                t = stamp(msg)
                if t <= 0:
                    return
                if last is not None and t < last:
                    raise ValueError('Joint-state simulation stamp moved backwards; restart the demo')
                if last is not None and t - last < 1 / a.rate - 1e-8:
                    return
                out = JointState()
                out.header = msg.header
                out.name, out.position, out.velocity = names, q, dq
                # No effort-as-acceleration convention: measured effort is not ddq.
                pub.publish(out)
                last = t
            except (ValueError, KeyError, IndexError) as e:
                warn('Joint relay', e)

        def metric_cb(kind):
            def cb(msg):
                try:
                    axes, center, quat = values(msg)
                    if stamp(msg) <= 0:
                        return
                    writer.writerow([kind, stamp(msg), *center, *axes, *quat,
                                     math.prod(axes), max(axes) / min(axes)])
                    log.flush()
                    # Scale ONLY the copies sent to RViz; raw values remain untouched.
                    scaled = copy.deepcopy(msg)
                    scaled.axes.x, scaled.axes.y, scaled.axes.z = [
                        x * scales[kind] for x in axes]
                    outputs[kind].publish(scaled)
                except (ValueError, OverflowError) as e:
                    warn(kind, e)
            return cb

        subs = [n.create_subscription(JointState, '/joint_states', joint_cb,
                                      qos_profile_sensor_data)]
        subs += [n.create_subscription(ManipulabilityEllipsoid, topic,
                                       metric_cb(kind), 10)
                 for kind, topic in RAW.items()]
        n.get_logger().info(f'Ordered metrics joints: {names}; {a.rate:g} Hz sim-time cap')
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if log is not None:
            log.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def gate(a, task_args):
    """Wait for moving simulation clock, controller pose, and both matching TCP ellipsoids."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from rosgraph_msgs.msg import Clock
    from smm_metrics.msg import ManipulabilityEllipsoid
    rclpy.init(args=[])
    n = Node('massage_demo_gate')
    seen = {}
    now_sim = None

    def clock_cb(msg):
        nonlocal now_sim
        now_sim = msg.clock.sec + 1e-9 * msg.clock.nanosec

    def cb(key):
        def receive(msg):
            try:
                if key == 'pose':
                    if msg.header.frame_id != 'world':
                        return
                    center = vec(msg.pose.position)
                    if not all(math.isfinite(x) for x in center):
                        return
                else:
                    _, center, _ = values(msg)
                seen[key] = (stamp(msg), time.monotonic(), center)
            except ValueError:
                return
        return receive

    subs = [n.create_subscription(Clock, '/clock', clock_cb, qos_profile_sensor_data),
            n.create_subscription(PoseStamped, '/smm_cartesian_controller/current_cartesian_state',
                                  cb('pose'), qos_profile_sensor_data)]
    subs += [n.create_subscription(ManipulabilityEllipsoid, topic, cb(k), 10)
             for k, topic in RAW.items()]
    deadline = time.monotonic() + a.timeout
    good_since = None
    ready = False
    try:
        n.get_logger().info('Waiting for controller pose and both TCP ellipsoids in world')
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=.1)
            wall = time.monotonic()
            good = now_sim is not None and all(
                k in seen and 0 < seen[k][0] and
                -.05 <= now_sim - seen[k][0] <= .5 and wall - seen[k][1] <= 2.
                for k in ('pose', *RAW))
            if good:
                good = all(math.dist(seen[k][2], seen['pose'][2]) <= .002
                           for k in RAW)
                good = good and all(n.count_publishers(topic) == 1 for topic in RAW.values())
            if good:
                if good_since is None:
                    good_since = now_sim
                if now_sim - good_since >= .5:
                    ready = True
                    break
            else:
                good_since = None
        if not ready:
            raise RuntimeError('M10 startup timeout: missing/stale metrics, wrong frame, duplicate publisher, or TCP center mismatch >2 mm. No trajectory sent.')
        n.get_logger().info('M10 startup PASS; invoking unchanged M09 preflight')
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    # Same process PID: launch tracks the actual executor and its exit status.
    os.execv(sys.executable, [sys.executable, '-u', *task_args])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    p = modes.add_parser('relay')
    p.add_argument('--data-dir', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--rate', type=float, default=20.)
    p.add_argument('--kin-scale', type=float, default=1.)
    p.add_argument('--dyn-scale', type=float, default=.1)
    g = modes.add_parser('gate')
    g.add_argument('--timeout', type=float, default=120.)
    g.add_argument('task_args', nargs=argparse.REMAINDER)
    a = parser.parse_args()
    if a.mode == 'relay':
        if not (math.isfinite(a.rate) and 1 <= a.rate <= 100 and
                all(math.isfinite(x) and 0 < x <= 10 for x in (a.kin_scale, a.dyn_scale))):
            parser.error('Invalid rate or display scale')
        return relay(a)
    task_args = a.task_args
    if task_args and task_args[0] == '--':
        task_args = task_args[1:]
    if not task_args or not math.isfinite(a.timeout) or a.timeout <= 0:
        parser.error('Gate requires an executor command and positive timeout')
    gate(a, task_args)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as e:
        print(f'M10 ERROR: {e}', file=sys.stderr, flush=True)
        sys.exit(1)
