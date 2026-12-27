#!/usr/bin/env python3
"""Read-only, sim-time contact-point pose and TF for the spherical massage tool.

Derives the same closest-point geometry as compliant_contact/contact_model.hpp,
from measured controller TCP pose and the already screened model/manifest.
No force estimation, task commands, changes to safety guards, or new URDF link.
"""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation


def vector(values, size):
    if isinstance(values, str):
        values = values.split()
    v = np.asarray(values, dtype=float)
    if v.shape != (size,) or not np.isfinite(v).all():
        raise ValueError(f'Expected {size} finite values')
    return v


def nearest_ellipsoid(x, a):
    """Closest ellipsoid point for an exterior sphere center; same equation
    and bisection bracket as the Gazebo compliant-contact implementation."""
    x = vector(x, 3)
    a = vector(a, 3)
    if np.any(a <= 0):
        raise ValueError('Ellipsoid radii must be positive')
    ax = tuple((a * x).tolist())
    aa = tuple((a * a).tolist())

    def f(l):
        return sum((u / (v + l)) ** 2 for u, v in zip(ax, aa)) - 1.

    if f(0.) <= 0.:
        raise ValueError('Sphere center inside ellipsoid; no valid contact-point visualization')
    lo, hi = 0., max(1e-8, float(np.linalg.norm(x) * np.max(a)))
    for _ in range(65):
        if f(hi) <= 0.:
            break
        hi *= 2.
    else:
        raise ValueError('Could not bracket ellipsoid projection')
    for _ in range(65):
        mid = (lo + hi) / 2.
        if f(mid) > 0.:
            lo = mid
        else:
            hi = mid
    p = a * a * x / (a * a + (lo + hi) / 2.)
    d = x - p
    D = float(np.linalg.norm(d))
    if not math.isfinite(D) or D <= 1e-12:
        raise ValueError('Undefined surface normal')
    return p, d / D


class ContactGeometry:
    def __init__(self, contact_plan, manifest):
        if contact_plan.get('result') != 'PASS':
            raise ValueError('Expected successful contact plan')
        self.offset = vector(contact_plan['sphere_center_offset_in_tcp_m'], 3)
        self.radius = float(contact_plan['sphere_radius_m'])
        params = manifest['params']
        if not math.isfinite(self.radius) or self.radius <= 0. or not math.isclose(
                self.radius, float(params['sphere_radius']), rel_tol=0., abs_tol=1e-10):
            raise ValueError('Contact-plan and manifest sphere radii differ')
        self.radii = vector(params['radii'], 3)
        if np.any(self.radii <= 0):
            raise ValueError('Invalid ellipsoid radii')
        pose = vector(params['expected_world_surface_pose'], 6)
        self.origin = pose[:3]
        self.R = Rotation.from_euler('xyz', pose[3:]).as_matrix()

    def point_and_orientation(self, tcp, quat):
        tcp = vector(tcp, 3)
        quat = vector(quat, 4)
        if abs(np.linalg.norm(quat) - 1.) > .01:
            raise ValueError('Invalid measured TCP quaternion')
        center = tcp + Rotation.from_quat(quat).apply(self.offset)
        _, nl = nearest_ellipsoid(self.R.T @ (center - self.origin), self.radii)
        n = self.R @ nl
        # The Gazebo model applies force ON THE SPHERE, at center - radius*n.
        # Do not use the closest point on the ellipsoid; those differ under
        # indentation and in free space.
        contact = center - self.radius * n
        # Frame +Z points outward from the phantom; +X is the projection of
        # the ellipsoid local +X onto the tangent plane (fallback to local Y).
        x = self.R[:, 0] - n * (n @ self.R[:, 0])
        if np.linalg.norm(x) < .1:
            x = self.R[:, 1] - n * (n @ self.R[:, 1])
        x /= np.linalg.norm(x)
        y = np.cross(n, x)
        orientation = Rotation.from_matrix(np.column_stack((x, y, n))).as_quat()
        return contact, orientation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contact-plan', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--rate', type=float, default=100.)
    args = parser.parse_args()
    if not math.isfinite(args.rate) or not 1. <= args.rate <= 100.:
        parser.error('--rate must be in [1,100] Hz')
    model = ContactGeometry(json.loads(args.contact_plan.read_text()),
                            json.loads(args.manifest.read_text()))

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from tf2_ros import TransformBroadcaster

    rclpy.init(args=[])
    node = Node('massage_contact_point_tf', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    publisher = node.create_publisher(PoseStamped, '/massage/contact_point_pose',
                                      qos_profile_sensor_data)
    broadcaster = TransformBroadcaster(node)
    last_ns = None
    last_warning = 0.
    period = round(1e9 / args.rate)

    def on_pose(msg):
        nonlocal last_ns, last_warning
        st = msg.header.stamp
        t = int(st.sec) * 1000000000 + int(st.nanosec)
        now = node.get_clock().now().nanoseconds
        if msg.header.frame_id != 'world' or t <= 0 or now <= 0:
            return
        if t > now + 50_000_000 or now - t > 100_000_000:
            return
        if last_ns is not None:
            if t < last_ns - 100_000_000:     # simulation clock reset
                last_ns = None
            elif t - last_ns < period - 1:
                return
        try:
            p, q = msg.pose.position, msg.pose.orientation
            point, quat = model.point_and_orientation((p.x, p.y, p.z),
                                                       (q.x, q.y, q.z, q.w))
            pose = PoseStamped()
            pose.header = msg.header        # original measured pose time; world
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, point)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, quat)
            tf = TransformStamped()
            tf.header = pose.header
            tf.child_frame_id = 'contact_point'
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, point)
            tf.transform.rotation = pose.pose.orientation
            broadcaster.sendTransform(tf)
            publisher.publish(pose)
            last_ns = t
        except (ValueError, ArithmeticError) as exc:
            if time.monotonic() - last_warning >= 5.:
                node.get_logger().warn(f'Contact point sample rejected: {exc}')
                last_warning = time.monotonic()

    sub = node.create_subscription(PoseStamped,
        '/smm_cartesian_controller/current_cartesian_state', on_pose,
        qos_profile_sensor_data)
    node.get_logger().info('Contact point visualization: world -> contact_point, '
                           '/massage/contact_point_pose; measured TCP and screened sphere/ellipsoid')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
