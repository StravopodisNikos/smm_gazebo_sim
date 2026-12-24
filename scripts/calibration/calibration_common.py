"""Shared read-only ROS subscriptions and stationary sample collection."""
import time
from collections import defaultdict, deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import WrenchStamped, PoseStamped, Vector3Stamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from rclpy.duration import Duration

PREFIX = '/smm_cartesian_controller/'
RAW = '/smm/k3d40_force_sensor_sim/raw_wrench'
WORLD = PREFIX + 'external_wrench'
POSE = PREFIX + 'current_cartesian_state'

def stamp(msg):
    s = msg.header.stamp
    return s.sec + s.nanosec * 1e-9

def xyz(v):
    return [v.x, v.y, v.z]

def rotation(q):
    a = np.array([q.x, q.y, q.z, q.w], dtype=float)
    a /= np.linalg.norm(a)
    x,y,z,w = a
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

class Monitor(Node):
    def __init__(self, name, debug=False, tf=False):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.data = defaultdict(lambda: deque(maxlen=200000))
        self.names = {}
        self.subs = []
        self.add('raw', RAW, WrenchStamped, lambda m: xyz(m.wrench.force))
        self.add('world', WORLD, WrenchStamped, lambda m: xyz(m.wrench.force))
        self.add('pose', POSE, PoseStamped, lambda m: xyz(m.pose.position))
        if debug:
            self.add('desired', PREFIX+'desired_cartesian_state_out', PoseStamped, lambda m: xyz(m.pose.position))
            self.add('error', PREFIX+'cartesian_error_state', Vector3Stamped, lambda m: xyz(m.vector))
            self.add('condition', PREFIX+'jacobian_condition', Float64, lambda m: [m.data], stamped=False)
            self.add('sigma', PREFIX+'jacobian_singular_values', JointState, lambda m: list(m.position))
            self.add('torque', PREFIX+'commanded_torque', JointState, lambda m: list(m.effort))
        if tf:
            self.tf = Buffer(cache_time=Duration(seconds=30.0), node=self)
            self.listener = TransformListener(self.tf, self)

    def add(self, key, topic, msg_type, extract, stamped=True):
        def cb(m):
            t = stamp(m) if stamped else self.get_clock().now().nanoseconds*1e-9
            values = np.asarray(extract(m), dtype=float)
            if values.size and (np.isfinite(values).all() or key=='condition'):
                self.data[key].append((t, *values))
                if hasattr(m, 'name'):
                    self.names[key] = list(m.name)
        self.subs.append(self.create_subscription(msg_type, topic, cb, qos_profile_sensor_data))

    def capture(self, seconds, keys=('raw','world','pose'), wall_timeout=300.0):
        """Collect a common simulation-time interval; bounded wall-clock wait."""
        if seconds <= 0:
            raise ValueError('duration must be positive')
        start = None
        deadline = time.monotonic()+wall_timeout
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = self.get_clock().now().nanoseconds*1e-9
            if start is None and now>0 and all(self.data[k] and abs(now-self.data[k][-1][0])<1.0 for k in keys):
                start = now
            if start is not None and now<start:
                raise RuntimeError('Simulation clock reset; restart diagnostic')
            if start is not None and now>=start+seconds:
                result = {k: np.asarray([r for r in self.data[k] if start<=r[0]<=start+seconds]) for k in keys}
                if all(len(v)>=2 for v in result.values()):
                    return result
                raise RuntimeError('Insufficient samples; check topic types and publishing rates')
        raise RuntimeError('Capture timed out in wall time; check /clock and topic availability')

def summary(a):
    return a[:,1:].mean(axis=0), a[:,1:].std(axis=0)

def save_csv(path, a, header='time_s,x,y,z'):
    np.savetxt(path, a, delimiter=',', header=header, comments='')

def close(node):
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
