"""Analytic reference derivatives for the screened 3R rectangle benchmark.

The trajectory geometry is unchanged. For the Cartesian edges, position,
linear velocity and acceleration are evaluated from the same quintic.
Joint-space transfers use exact joint quintics and the geometric Jacobian.
No ROS imports; testable offline.
"""
import numpy as np


def quintic_state(t, duration):
    r = float(np.clip(t / duration, 0., 1.))
    h = r**3 * (10. + r * (-15. + 6. * r))
    dh = 30. * r**2 * (1. - r)**2 / duration
    ddh = 60. * r * (1. - r) * (1. - 2. * r) / duration**2
    return h, dh, ddh


def geometric_rates(robot, W, J, qdot):
    """World-frame geometric angular Jacobian and its time derivative, plus Jdot.

    All three active joints are revolute and on the TCP chain (Robot contract).
    Use URDF tree order, not the numerical order of the joint_names array.
    """
    axes = np.zeros((3, 3))
    origins = np.zeros((3, 3))
    order = []
    for parent, _, origin, axis, i in robot.joints:
        if axis is not None:
            T = W[parent] @ origin
            axes[i] = T[:3, :3] @ axis
            origins[i] = T[:3, 3]
            order.append(i)

    tcp = W['tcp'][:3, 3]
    v = J @ qdot
    Jdot = np.zeros((3, 3))
    Jwdot = np.zeros((3, 3))
    for k, i in enumerate(order):
        w_before = np.zeros(3)
        v_origin = np.zeros(3)
        for j in order[:k]:
            w_before += axes[j] * qdot[j]
            v_origin += np.cross(axes[j], origins[i] - origins[j]) * qdot[j]
        adot = np.cross(w_before, axes[i])
        Jwdot[:, i] = adot
        Jdot[:, i] = np.cross(adot, tcp - origins[i]) + np.cross(axes[i], v - v_origin)
    return axes.T, Jdot, Jwdot


class RectangleReference:
    def __init__(self, report, times, qs):
        self.home = np.asarray(report['home_q_rad'], float)
        self.anchor = np.asarray(report['anchor_q_rad'], float)
        self.corners = np.asarray(report['corners_m'], float)
        self.side_time = float(report['side_duration_s'])
        self.transit_time = float(report['transit_duration_s'])
        self.transit = np.linalg.norm(self.anchor - self.home) > 1e-8
        self.lead = self.transit_time if self.transit else 0.
        self.total = 4. * self.side_time + 2. * self.lead
        self.t = np.asarray(times, float)
        self.qs = np.asarray(qs, float)
        if (self.qs.shape != (len(self.t), 3) or self.corners.shape != (5, 3)
                or not np.isfinite(np.r_[self.t, self.qs.ravel(), self.corners.ravel(),
                                         self.home, self.anchor, self.total]).all()
                or len(self.t) < 2 or np.any(np.diff(self.t) <= 0.)
                or abs(self.t[0]) > 1e-8 or abs(self.t[-1] - self.total) > 1e-6
                or abs(float(report['duration_s']) - self.total) > 1e-6
                or self.side_time <= 0. or self.transit_time <= 0.):
            raise ValueError('Reference timing/geometry does not match the screened plan')

    def evaluate(self, robot, elapsed):
        """Return stage, q, p, W, J, v, omega, a, alpha.

        Orientation is derived from the screened IK branch; on sides its
        rates are evaluated from differential IK at the interpolated joint
        state (not from differentiated, noisy, measured robot poses).
        """
        t = float(np.clip(elapsed, 0., self.total))
        side_end = self.lead + 4. * self.side_time
        is_joint = self.transit and (t < self.lead or t >= side_end)
        if is_joint:
            if t < self.lead:
                stage, q0, q1, local = 'approach', self.home, self.anchor, t
            else:
                stage, q0, q1, local = 'return', self.anchor, self.home, t - side_end
            h, dh, ddh = quintic_state(local, self.transit_time)
            delta = q1 - q0
            q = q0 + h * delta
            dq = dh * delta
            ddq = ddh * delta
            W, p, J = robot.fk(q)
            Jw, Jdot, Jwdot = geometric_rates(robot, W, J, dq)
            v = J @ dq
            a = J @ ddq + Jdot @ dq
        else:
            local = t - self.lead
            k = min(3, max(0, int(local / self.side_time)))
            stage = f'side_{k+1}'
            h, dh, ddh = quintic_state(local - k*self.side_time, self.side_time)
            delta = self.corners[k+1] - self.corners[k]
            p = self.corners[k] + h * delta
            v = dh * delta
            a = ddh * delta
            q = np.array([np.interp(t, self.t, self.qs[:, i]) for i in range(3)])
            W, _, J = robot.fk(q)
            dq = np.linalg.solve(J, v)
            Jw, Jdot, Jwdot = geometric_rates(robot, W, J, dq)
            ddq = np.linalg.solve(J, a - Jdot @ dq)
        omega = Jw @ dq
        alpha = Jw @ ddq + Jwdot @ dq
        if elapsed > self.total:
            stage = 'final_hold'
        return stage, q, p, W, J, v, omega, a, alpha
