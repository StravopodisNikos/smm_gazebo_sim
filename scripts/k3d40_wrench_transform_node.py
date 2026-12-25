#!/usr/bin/env python3
"""M12: K3D40 force-frame conversion with URDF-based payload gravity compensation.

The simulated force sensor measures the distal tool load at a fixed joint.
Force-only, environment-on-robot convention; never fabricates a torque.
No robot commands. No estimator adaptation after initial stationary tare.
Run --self-test or --check-urdf PATH without ROS to verify the model/math.
"""
from collections import deque
from math import hypot, isfinite, sqrt
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vector(values, size=3):
    a = tuple(float(x) for x in values)
    require(len(a) == size and all(isfinite(x) for x in a), 'Invalid numeric vector')
    return a


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def scale(a, k):
    return tuple(k*x for x in a)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def rotate(v, q):
    """Quaternion xyzw, active rotation from sensor to world."""
    q = vector(q, 4)
    nq = hypot(*q)
    require(abs(nq-1.) < .01, 'Non-unit TF quaternion')
    q = scale(q, 1./nq)
    u, w = q[:3], q[3]
    return add(add(scale(u, 2.*dot(u, v)), scale(v, w*w-dot(u, u))),
               scale(cross(u, v), 2.*w))


def inverse_rotate(v, q):
    return rotate(v, (-q[0], -q[1], -q[2], q[3]))


def rotation_matrix(flat):
    m = vector(flat, 9)
    rows = (m[0:3], m[3:6], m[6:9])
    require(all(abs(dot(rows[i], rows[j]) - (1. if i == j else 0.)) < 1e-6
                for i in range(3) for j in range(3)), 'raw_to_sensor_matrix must be orthonormal')
    return rows


def remap(raw, matrix, sign):
    return tuple(sign*dot(row, raw) for row in matrix)


def distal_mass(xml, joint_name, sensor_frame):
    """Sum masses strictly downstream of the sensed joint in the live URDF.

    Massless TF-only links are fine; upstream sensor housing/arm mass excluded.
    This implementation is for a rigid distal tool. Fail if the sensed load
    boundary is wrong or a distal joint moves, or gravity is explicitly disabled.
    """
    root = ET.fromstring(xml)
    require(root.tag == 'robot', 'Expected expanded URDF robot root')
    links = {e.attrib['name']: e for e in root.findall('link')}
    joints = {e.attrib['name']: e for e in root.findall('joint')}
    require(len(links) == len(root.findall('link')) and len(joints) == len(root.findall('joint')),
            'Duplicate URDF link or joint name')
    require(joint_name in joints, f'Sensed load joint not found: {joint_name}')
    joint = joints[joint_name]
    require(joint.find('parent').get('link') == sensor_frame and joint.get('type') == 'fixed',
            'Sensed joint must be fixed with the measurement frame as parent')
    child = joint.find('child').get('link')
    children = {}
    for j in joints.values():
        children.setdefault(j.find('parent').get('link'), []).append(j)
    # The legacy Gazebo sensor is parent-frame, child-on-parent. Check these
    # declarations if present, rather than silently accepting a different sign.
    for g in root.findall('gazebo'):
        if g.get('reference') != joint_name:
            continue
        for s in g.findall('sensor'):
            if s.get('type') != 'force_torque':
                continue
            ft = s.find('force_torque')
            if ft is not None:
                require(ft.findtext('frame', '').strip() == 'parent' and
                        ft.findtext('measure_direction', '').strip() == 'child_to_parent',
                        'Unexpected Gazebo force sensor frame or direction')
    masses = {}
    stack = [child]
    while stack:
        name = stack.pop()
        require(name in links and name not in masses, 'Invalid/cyclic distal URDF link tree')
        mass = links[name].find('inertial/mass')
        value = float(mass.attrib['value']) if mass is not None else 0.
        require(isfinite(value) and value >= 0., f'Invalid mass for {name}')
        if mass is None:
            require(links[name].find('inertial') is None, f'Missing inertial mass for {name}')
        masses[name] = value
        for j in children.get(name, []):
            require(j.get('type') == 'fixed', f'Distal load not rigid: {j.get("name")}')
            stack.append(j.find('child').get('link'))
    for g in root.findall('gazebo'):
        if g.get('reference') in masses:
            for k in ('gravity', 'turnGravityOff'):
                e = g.findtext(k)
                if e is not None:
                    disabled = e.strip().lower() in (('false', '0') if k == 'gravity' else ('true', '1'))
                    require(not disabled, f'Gravity disabled for {g.get("reference")} in URDF')
    total = sum(masses.values())
    require(total > 0. and isfinite(total), 'Distal tool mass is zero/invalid')
    return total, masses


def compensate_sensor(raw, matrix, sign, q, weight_world, bias=(0., 0., 0.)):
    """Return signed/remapped measurement, gravity-free sensor force, world force."""
    measured = remap(raw, matrix, sign)
    residual = sub(measured, inverse_rotate(weight_world, q))
    return measured, residual, rotate(sub(residual, bias), q)


def self_test():
    xml = '''<robot name="test"><link name="base"><inertial><mass value="10"/></inertial></link>
    <link name="sensor"><inertial><mass value="0.5"/></inertial></link>
    <link name="tool"><inertial><mass value="0.211"/></inertial></link><link name="tcp"/>
    <link name="tip"><inertial><mass value="0.001"/></inertial></link>
    <joint name="up" type="fixed"><parent link="base"/><child link="sensor"/></joint>
    <joint name="cut" type="fixed"><parent link="sensor"/><child link="tool"/></joint>
    <joint name="a" type="fixed"><parent link="tool"/><child link="tcp"/></joint>
    <joint name="b" type="fixed"><parent link="tool"/><child link="tip"/></joint></robot>'''
    mass, links = distal_mass(xml, 'cut', 'sensor')
    assert abs(mass-.212) < 1e-12 and set(links) == {'tool','tcp','tip'}
    # Test the actual nonidentity remapping and both sign conventions; no-contact
    # load cancels at any orientation, and a known world contact is preserved.
    A = rotation_matrix([1,0,0,0,0,1,0,-1,0])
    AT = tuple(zip(*A)); g = (0.,0.,-9.81*mass); bias=(.02,-.03,.01)
    for q in [(0.,0.,0.,1.), (0.,sqrt(.5),0.,sqrt(.5)), (sqrt(.5),0.,0.,sqrt(.5)), (.5,.5,.5,.5)]:
        for f in [(0.,0.,0.),(.3,-.6,2.),(-1.,0.,5.)]:
            for sign in (-1.,1.):
                raw = remap(add(inverse_rotate(add(g, f), q), bias), AT, sign)
                _,_,out=compensate_sensor(raw,A,sign,q,g,bias)
                assert hypot(*sub(out,f)) < 1e-12, (q,f,out)
    for bad in [xml.replace('value="0.211"','value="-0.211"'),
                xml.replace('name="b" type="fixed"','name="b" type="revolute"')]:
        try: distal_mass(bad, 'cut', 'sensor')
        except ValueError: pass
        else: raise AssertionError('Invalid model accepted')
    print('M12 SELF-TEST PASS: distal mass, frame mapping, gravity and contact preservation')


def run_ros_node(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    from geometry_msgs.msg import WrenchStamped
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener, TransformException

    class K3D40WrenchTransformNode(Node):
        def __init__(self):
            super().__init__('k3d40_wrench_transform_node')
            defaults = {
                'input_topic':'/smm/k3d40_force_sensor_sim/raw_wrench',
                'output_topic':'/smm_cartesian_controller/external_wrench',
                'raw_to_sensor_matrix':[1.,0.,0.,0.,1.,0.,0.,0.,1.],
                'fixed_frame':'world','sensor_frame':'force_sensor_meas_frame',
                'force_sign':1.,'force_limit':50.,'force_deadband':.05,
                'subtract_initial_bias':True,'bias_sample_count':100,
                'gravity_compensation':True,
                'gravity_world_m_s2':[0.,0.,-9.81],
                'robot_description_node':'/robot_state_publisher',
                'load_joint':'',  # defaults to <sensor_frame>__massage_tool
                'max_initial_bias_N':.5,'max_initial_std_N':.15,
                'joint_states_topic':'/joint_states',
                'max_sample_age_s':.085,
                'diagnostic_prefix':'/smm/k3d40_force_sensor_sim',
            }
            for name,value in defaults.items(): self.declare_parameter(name,value)
            def p(name): return self.get_parameter(name).value
            self.input_topic=p('input_topic'); self.output_topic=p('output_topic')
            self.fixed_frame=p('fixed_frame'); self.sensor_frame=p('sensor_frame')
            self.A=rotation_matrix(p('raw_to_sensor_matrix')); self.sign=float(p('force_sign'))
            require(self.sign in (-1.,1.), 'force_sign must be +1 or -1')
            self.limit=float(p('force_limit')); self.deadband=float(p('force_deadband'))
            require(isfinite(self.limit) and isfinite(self.deadband) and 0<=self.deadband<self.limit,
                    'Invalid force_limit or force_deadband')
            self.comp=bool(p('gravity_compensation')); self.g=vector(p('gravity_world_m_s2'))
            require(not self.comp or self.fixed_frame=='world', 'gravity compensation expects a world-fixed frame named world')
            self.load_joint=p('load_joint') or self.sensor_frame+'__massage_tool'
            self.tare=bool(p('subtract_initial_bias')); self.count=int(p('bias_sample_count'))
            self.maxbias=float(p('max_initial_bias_N')); self.maxstd=float(p('max_initial_std_N'))
            self.maxage=float(p('max_sample_age_s'))
            require(1<=self.count<=10000 and 0<self.maxbias<=1. and 0<self.maxstd<=.5 and .01<=self.maxage<.1,
                    'Invalid tare/sample-age settings (M09 force age hard limit is 0.1 s)')
            self.bias=(0.,0.,0.); self.bias_ready=not self.tare; self.window=deque(maxlen=self.count)
            self.mass=None if self.comp else 0.; self.weight=(0.,0.,0.)
            self.fault=False; self.laststamp=None; self.pending=deque(maxlen=128)
            self.future=None; self.warnings={}; self.last_joint=None
            self.tf_buffer=Buffer(node=self); self.tf_listener=TransformListener(self.tf_buffer,self)
            self.publisher=self.create_publisher(WrenchStamped,self.output_topic,10)
            prefix=p('diagnostic_prefix').rstrip('/')
            self.diag={name:self.create_publisher(WrenchStamped,prefix+'/'+name,10)
                       for name in ('uncompensated_world','gravity_world','compensated_world_unfiltered')}
            self.subscription=self.create_subscription(WrenchStamped,self.input_topic,self.raw_wrench_callback,qos_profile_sensor_data)
            self.joint_subscription=self.create_subscription(JointState,p('joint_states_topic'),self.joint_cb,qos_profile_sensor_data) if self.comp and self.tare else None
            service=p('robot_description_node').rstrip('/')+'/get_parameters'
            self.client=self.create_client(GetParameters,service) if self.comp else None
            self.timer=self.create_timer(.01,self.process)
            self.get_logger().info(f'M12 K3D40: gravity_compensation={self.comp}, load_joint={self.load_joint}, input={self.input_topic}, output={self.output_topic}')
            if self.comp:
                self.get_logger().info('Waiting for live robot_description; no compensated force is published until model and tare are ready')
            else:
                self.get_logger().warn('Gravity compensation disabled: legacy sensor-frame startup tare')

        def warn(self,key,msg):
            # rclpy logger throttling is per call site; keep independent keys.
            import time
            now=time.monotonic()
            if now-self.warnings.get(key,-100.)>=2.:
                self.warnings[key]=now;self.get_logger().warn(msg)

        def get_model(self):
            if self.mass is not None or self.fault: return
            if self.future is None:
                if not self.client.service_is_ready():
                    self.warn('model_wait','Waiting for robot_state_publisher/get_parameters');return
                req=GetParameters.Request();req.names=['robot_description']; self.future=self.client.call_async(req)
                return
            if not self.future.done(): return
            try:
                response=self.future.result()
                require(len(response.values)==1 and response.values[0].type==ParameterType.PARAMETER_STRING,
                        'Missing robot_description parameter')
                self.mass,masses=distal_mass(response.values[0].string_value,self.load_joint,self.sensor_frame)
                self.weight=scale(self.g,self.mass)
                self.get_logger().info(f'M12 payload model PASS: mass={self.mass:.6f} kg; links={masses}; gravity_world_N={self.weight}')
            except Exception as exc:
                self.fault=True;self.get_logger().error(f'M12 payload model FAULT: {exc}; no compensated output')

        def joint_cb(self,msg):
            # Reject missing/invalid active-joint velocity feedback during tare.
            ns=Time.from_msg(msg.header.stamp).nanoseconds
            v=tuple(float(x) for x in msg.velocity)
            quiet=(bool(v) and len(v)==len(msg.name) and
                   all(isfinite(x) and abs(x)<=.01 for x in v))
            self.last_joint=(ns,quiet)
            if not self.bias_ready and not quiet:self.window.clear()

        def raw_wrench_callback(self,msg):
            if self.fault or self.mass is None:return
            stamp=Time.from_msg(msg.header.stamp)
            ns=stamp.nanoseconds
            if ns<=0:
                self.warn('stamp','Ignoring unstamped raw force (need Gazebo simulation time)');return
            if self.laststamp is not None and ns<self.laststamp:
                self.fault=True;self.pending.clear();self.get_logger().error('Raw force stamp moved backwards; restart the sensor pipeline');return
            if self.laststamp==ns:return
            self.laststamp=ns
            self.pending.append((stamp,msg))
            self.process()

        def send(self,publisher,stamp,force):
            msg=WrenchStamped();msg.header.stamp=stamp.to_msg();msg.header.frame_id=self.fixed_frame
            msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z=map(float,force)
            # 3-axis K3D40: no measured torque.
            publisher.publish(msg)

        def process(self):
            if self.fault:return
            self.get_model()
            if self.mass is None or self.fault:return
            while self.pending:
                stamp,msg=self.pending[0]
                age=(self.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
                if age < -.05:
                    self.pending.popleft();self.warn('clock','Raw wrench timestamp ahead of node clock; check use_sim_time');continue
                if age > self.maxage:
                    self.pending.popleft();self.warn('stale','Dropping stale raw wrench / waiting for matching TF');continue
                # Wait asynchronously for robot_state_publisher to reach the raw
                # timestamp. Never rotate with latest TF or re-stamp stale data.
                try:
                    tf=self.tf_buffer.lookup_transform(self.fixed_frame,self.sensor_frame,stamp)
                except TransformException:
                    return
                self.pending.popleft()
                try:
                    self.measure(stamp,msg,tf)
                except ValueError as exc:
                    self.warn('invalid',f'Dropping invalid wrench: {exc}')

        def measure(self,stamp,msg,tf):
            raw=vector((msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z))
            require(max(abs(x) for x in raw)<self.limit,'Raw sensor axis overrange; check contact/load')
            r=tf.transform.rotation;q=vector((r.x,r.y,r.z,r.w),4)
            measured,residual,_=compensate_sensor(raw,self.A,self.sign,q,self.weight)
            self.send(self.diag['uncompensated_world'],stamp,rotate(measured,q))
            self.send(self.diag['gravity_world'],stamp,self.weight)
            if not self.bias_ready:
                # During startup only, verify small residual after gravity removal.
                # Never learn a moving baseline or update tare during the task.
                if self.comp:
                    j=self.last_joint
                    now=self.get_clock().now().nanoseconds
                    if j is None or j[0]<=0 or not j[1] or not -.05<=(now-j[0])*1e-9<=.1:
                        self.window.clear();self.warn('tare_motion','Waiting for fresh stationary joint velocities before M12 tare');return
                if self.comp and hypot(*residual)>self.maxbias:
                    self.window.clear(); self.warn('tare_load',f'M12 tare rejected: gravity-compensated residual {hypot(*residual):.3f} N > {self.maxbias:.3f} N; check unloaded stationary home, sign and payload model');return
                self.window.append(residual)
                if len(self.window)<self.count:return
                mean=tuple(sum(v[i] for v in self.window)/len(self.window) for i in range(3))
                stdev=tuple(sqrt(sum((v[i]-mean[i])**2 for v in self.window)/len(self.window)) for i in range(3))
                if self.comp and max(stdev)>self.maxstd:
                    self.warn('tare_noise',f'M12 tare not stationary: std={stdev} N');return
                self.bias=mean;self.bias_ready=True;self.window.clear()
                self.get_logger().info(f'M12 TARE PASS: residual sensor bias={self.bias} N; std={stdev} N; tare now frozen')
            corrected=rotate(sub(residual,self.bias),q)
            self.send(self.diag['compensated_world_unfiltered'],stamp,corrected)
            # Keep the existing per-component deadband; never smooth/clip away
            # a force overshoot. An invalid overrange withholds fresh feedback.
            require(max(abs(x) for x in corrected)<self.limit,'Corrected force overrange')
            output=tuple(0. if abs(x)<self.deadband else x for x in corrected)
            self.send(self.publisher,stamp,output)

    rclpy.init(args=args)
    node=None
    try:
        node=K3D40WrenchTransformNode();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    if sys.argv[1:]==['--self-test']:
        self_test()
    elif len(sys.argv)==3 and sys.argv[1]=='--check-urdf':
        total,links=distal_mass(Path(sys.argv[2]).read_text(),'force_sensor_meas_frame__massage_tool','force_sensor_meas_frame')
        print(f'M12 model PASS: distal links={links}; total={total:.6f} kg; weight={total*9.81:.6f} N')
    else:
        run_ros_node()
