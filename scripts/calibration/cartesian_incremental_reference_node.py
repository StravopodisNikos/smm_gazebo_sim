#!/usr/bin/env python3
"""One-shot, feedback-gated Cartesian reference generator for SMM calibration.

Uses the measured initial TCP pose, preserves its orientation, and sends N
linearly spaced absolute PoseStamped references for a requested world-frame
relative translation. No controller internals or force measurements are changed.

An optional Float64 Jacobian condition-number guard prevents advancement when
conditioning becomes unacceptable. This is not a motion planner or emergency stop.
Motion convergence uses the node clock. A wall-clock watchdog also bounds
waiting when simulation runs slowly or stops. Static waypoint frames are
visualization-only and remain available while this node is alive.
"""

import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import StaticTransformBroadcaster
from std_msgs.msg import Float64


def distance(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def interpolate(start, delta, k, n):
    return tuple(x + k / n * dx for x, dx in zip(start, delta))


class CartesianIncrementalReference(Node):
    def __init__(self):
        super().__init__('cartesian_incremental_reference_node')
        defaults = {
            'current_topic': '/smm_cartesian_controller/current_cartesian_state',
            'command_topic': '/smm_cartesian_controller/desired_cartesian_state',
            'fixed_frame': 'world',
            'delta_xyz': [0.0, -0.02, 0.0],
            'steps': 10,
            'max_step_m': 0.01,
            'max_delta_m': 0.50,
            'position_tolerance_m': 0.001,
            'settle_time_s': 0.25,
            'waypoint_timeout_s': 3.0,
            'waypoint_wall_timeout_s': 45.0,
            'startup_wall_timeout_s': 30.0,
            'status_period_wall_s': 2.0,
            'publish_waypoint_tf': True,
            'keep_waypoint_tf_alive': True,
            'waypoint_tf_prefix': 'calibration_path',
            'feedback_timeout_s': 1.0,
            'condition_topic': '/smm_cartesian_controller/jacobian_condition',
            'condition_limit': 0.0,  # disabled until diagnostic topic type is confirmed
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        for name in defaults:
            setattr(self, name, self.get_parameter(name).value)

        self.delta_xyz = tuple(self.delta_xyz)
        if len(self.delta_xyz) != 3 or not all(map(math.isfinite, self.delta_xyz)):
            raise ValueError('delta_xyz must contain three finite doubles in metres')
        if not 1 <= self.steps <= 500:
            raise ValueError('steps must be between 1 and 500')
        if not self.waypoint_tf_prefix or '/' in self.waypoint_tf_prefix or any(c.isspace() for c in self.waypoint_tf_prefix):
            raise ValueError('waypoint_tf_prefix must be a nonempty frame prefix without spaces or slashes')
        for name in ('max_step_m', 'max_delta_m', 'position_tolerance_m',
                     'settle_time_s', 'waypoint_timeout_s', 'feedback_timeout_s',
                     'waypoint_wall_timeout_s', 'startup_wall_timeout_s', 'status_period_wall_s'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        if not math.isfinite(self.condition_limit) or self.condition_limit < 0.0:
            raise ValueError('condition_limit must be finite and nonnegative')
        length = distance(self.delta_xyz, (0.0, 0.0, 0.0))
        if length == 0.0 or length > self.max_delta_m:
            raise ValueError(f'Displacement must be nonzero and <= {self.max_delta_m} m')
        if length / self.steps > self.max_step_m + 1e-12:
            raise ValueError('Requested waypoint spacing exceeds max_step_m; increase steps')
        if self.position_tolerance_m >= length / self.steps:
            raise ValueError('position_tolerance_m must be smaller than waypoint spacing')
        if self.settle_time_s >= self.waypoint_timeout_s:
            raise ValueError('settle_time_s must be smaller than waypoint_timeout_s')

        self.pose = None
        self.pose_rx = None
        self.pose_seq = 0
        self.condition = None
        self.condition_rx = None
        self.start = None
        self.orientation = None
        self.target = None
        self.k = 0
        self.sent_at = None
        self.sent_pose_seq = 0
        self.in_tol_since = None
        self.done = False
        self.success = False
        self.last_wait_log = None
        self.wall_started = time.monotonic()
        self.wall_sent = None
        self.last_status_wall = None
        self.last_evaluated_pose_seq = 0
        self.tf_broadcaster = StaticTransformBroadcaster(self) if self.publish_waypoint_tf else None
        self.tf_prefix = f"{self.waypoint_tf_prefix}_{time.time_ns()}"

        self.publisher = self.create_publisher(PoseStamped, self.command_topic, 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, self.current_topic, self.pose_callback, qos_profile_sensor_data)
        self.condition_sub = None
        if self.condition_limit > 0.0:
            self.condition_sub = self.create_subscription(
                Float64, self.condition_topic, self.condition_callback, qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'Waiting for TCP feedback in {self.fixed_frame}; delta={self.delta_xyz} m, '
            f'waypoints={self.steps}, spacing={1000.0 * length / self.steps:.3f} mm. '
            f'Condition guard: {self.condition_limit if self.condition_limit > 0 else "OFF"}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose_callback(self, msg):
        if self.done:
            return
        if msg.header.frame_id != self.fixed_frame:
            self.abort(f'Unexpected TCP frame {msg.header.frame_id!r}; expected {self.fixed_frame!r}')
            return
        p, q = msg.pose.position, msg.pose.orientation
        xyz = (p.x, p.y, p.z)
        quat = (q.x, q.y, q.z, q.w)
        norm = math.sqrt(sum(v * v for v in quat))
        if not all(map(math.isfinite, xyz + quat)) or not math.isfinite(norm) or norm < 1e-8:
            self.abort('Invalid TCP pose or orientation')
            return
        self.pose = (xyz, tuple(v / norm for v in quat))
        self.pose_rx = self.now()
        self.pose_seq += 1

    def condition_callback(self, msg):
        self.condition = float(msg.data)
        self.condition_rx = self.now()

    def abort(self, reason):
        if self.done:
            return
        self.done = True
        self.success = False
        self.get_logger().error(
            f'ABORT: {reason}. No further targets will be sent. '
            'The controller may continue holding the last target; this is not an emergency stop.')

    def wait_log(self, now, reason):
        if self.last_wait_log is None or now - self.last_wait_log >= 2.0:
            self.get_logger().info(reason)
            self.last_wait_log = now

    def guard(self, now):
        if self.condition_limit <= 0.0:
            return None
        if self.condition_rx is None or not 0.0 <= now - self.condition_rx <= self.feedback_timeout_s:
            return 'Waiting for fresh Jacobian condition feedback (Float64)'
        if not math.isfinite(self.condition) or self.condition > self.condition_limit or self.condition < 1.0:
            return f'Jacobian condition {self.condition} invalid or above limit {self.condition_limit}'
        return None

    def send_next(self, now):
        self.k += 1
        self.target = interpolate(self.start, self.delta_xyz, self.k, self.steps)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.fixed_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.target
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = self.orientation
        self.sent_at = now
        self.wall_sent = time.monotonic()
        self.last_status_wall = None
        self.sent_pose_seq = self.pose_seq
        self.in_tol_since = None
        self.publisher.publish(msg)
        self.get_logger().info(f'Waypoint {self.k}/{self.steps}: {self.target} m')

    def publish_path(self):
        if self.tf_broadcaster is None:
            return
        stamp = self.get_clock().now().to_msg()
        frames = []
        for k in range(self.steps + 1):
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.fixed_frame
            suffix = 'start' if k == 0 else 'goal' if k == self.steps else f'wp_{k:03d}'
            transform.child_frame_id = f'{self.tf_prefix}_{suffix}'
            (transform.transform.translation.x, transform.transform.translation.y,
             transform.transform.translation.z) = interpolate(self.start, self.delta_xyz, k, self.steps)
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = self.orientation
            frames.append(transform)
        self.tf_broadcaster.sendTransform(frames)
        self.get_logger().info(f'Published {len(frames)} static waypoint TFs: {self.tf_prefix}_*')

    def wall_watchdog(self):
        # Called by the main loop, not a ROS-time timer, so it also runs if /clock stops.
        if self.done:
            return
        wall = time.monotonic()
        if self.start is None:
            if wall - self.wall_started >= self.startup_wall_timeout_s:
                self.abort('Startup wall-time timeout; check /clock, feedback and command subscriber')
            return
        if self.wall_sent is None:
            return
        error_mm = 1000.0 * distance(self.pose[0], self.target)
        if wall - self.wall_sent >= self.waypoint_wall_timeout_s:
            self.abort(f'Waypoint {self.k}/{self.steps} wall-time timeout; position error={error_mm:.3f} mm')
            return
        if self.last_status_wall is None or wall - self.last_status_wall >= self.status_period_wall_s:
            sim_elapsed = self.now() - self.sent_at
            condition = f'{self.condition:.2f}' if self.condition is not None else 'n/a'
            self.get_logger().info(
                f'Waypoint {self.k}/{self.steps}: error={error_mm:.3f} mm '
                f'(target <= {1000*self.position_tolerance_m:.3f} mm), '
                f'elapsed={sim_elapsed:.2f}/{self.waypoint_timeout_s:g} sim s, '
                f'condition={condition}')
            self.last_status_wall = wall

    def tick(self):
        if self.done:
            return
        now = self.now()
        # Do not advance until feedback is fresh and the command topic has a subscriber.
        problem = None
        if self.pose_rx is None or not 0.0 <= now - self.pose_rx <= self.feedback_timeout_s:
            problem = 'Waiting for fresh TCP pose feedback'
        elif self.publisher.get_subscription_count() == 0:
            problem = 'Waiting for a command-topic subscriber'
        else:
            problem = self.guard(now)
        if problem:
            if self.start is None:
                # Excessive or non-finite initial conditioning is an explicit refusal.
                if problem.startswith('Jacobian condition '):
                    self.abort(problem)
                else:
                    self.wait_log(now, problem)
            else:
                self.abort(problem)
            return

        if self.start is None:
            self.start, self.orientation = self.pose
            goal = interpolate(self.start, self.delta_xyz, self.steps, self.steps)
            self.get_logger().info(f'Initial TCP: {self.start}; final target: {goal} m')
            self.publish_path()
            self.send_next(now)
            return

        if now < self.sent_at:
            self.abort('Simulation clock moved backwards')
            return
        if now - self.sent_at > self.waypoint_timeout_s:
            self.abort(f'Waypoint {self.k}/{self.steps} timed out; '
                       f'position error={1000 * distance(self.pose[0], self.target):.3f} mm')
            return
        if self.pose_seq <= max(self.sent_pose_seq, self.last_evaluated_pose_seq):
            return
        self.last_evaluated_pose_seq = self.pose_seq
        error = distance(self.pose[0], self.target)
        if error > self.position_tolerance_m:
            self.in_tol_since = None
            return
        if self.in_tol_since is None:
            self.in_tol_since = self.pose_rx
            return
        if self.pose_rx - self.in_tol_since < self.settle_time_s:
            return
        self.get_logger().info(f'Waypoint {self.k}/{self.steps} reached; error={1000 * error:.3f} mm')
        if self.k == self.steps:
            self.done = True
            self.success = True
            self.get_logger().info(f'COMPLETE: final measured TCP={self.pose[0]} m')
        else:
            self.send_next(now)


def main(args=None):
    rclpy.init(args=args)
    node = None
    status = 1
    try:
        node = CartesianIncrementalReference()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
            node.wall_watchdog()
        status = 0 if node.success else 1
        if (node.start is not None and node.tf_broadcaster is not None
                and node.keep_waypoint_tf_alive and rclpy.ok()):
            node.get_logger().info('Motion ended. Waypoint TFs remain visible; Ctrl+C to exit. No more commands will be published.')
            try:
                while rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.2)
            except KeyboardInterrupt:
                pass
    except KeyboardInterrupt:
        status = 130
    except Exception as exc:
        print(f'Cartesian reference generator: {exc}', file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
