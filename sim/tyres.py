"""Tyre friction for the skid-steer drive, computed here instead of by PhysX (docs/skid_steer.md).

PhysX keeps the full lateral grip of a wheel that already slides lengthwise, so the simulated robot
hardly turned while driving. Here each wheel has Coulomb friction against the direction in which it
really slides, with a little more grip sideways than lengthwise. The forces are found for the end of
the physics step (implicitly), which is stable at 180 Hz. Numpy only.
"""

import numpy as np

EPS = 0.002         # m/s, below this sliding speed the friction fades out


class Tyres:

    def __init__(self, contacts, mass, yaw_inertia, friction, lateral_grip, dt, height=0.0):
        """contacts: [n, 2] x, y of the wheels from the center of mass; lateral_grip: sideways / lengthwise,
        height: of the center of mass above the floor."""
        self.arms, self.mu, self.dt = np.asarray(contacts, float), friction, dt
        self.scale = np.array([1.0, lateral_grip])
        # Sliding speed of the wheels = jac @ (vx, vy, yaw rate) - rim speed, the sideways part scaled
        self.jac = np.zeros((len(self.arms), 2, 3))
        self.jac[:, 0, 0] = self.jac[:, 1, 1] = 1
        self.jac[:, 0, 2], self.jac[:, 1, 2] = -self.arms[:, 1], self.arms[:, 0]
        self.jac *= self.scale[:, None]
        self.inertia = np.diag([mass, mass, yaw_inertia]) / dt
        self.balance = np.linalg.pinv(np.stack([np.ones(len(self.arms)), *self.arms.T]))
        self.height = height

    def even_loads(self, total, push=(0.0, 0.0)):
        """Most even split of the weight on the wheels; push: sum of the tyre forces, which tilts the body."""
        return np.maximum(self.balance @ [total, -self.height * push[0], -self.height * push[1]], 0.0)

    def forces(self, velocity, rim, loads, gravity=(0.0, 0.0)):
        """Force x, y of the floor on every wheel [n, 2] in the robot frame.

        velocity: (vx, vy, yaw rate) of the center of mass in the robot frame, rim: speed of each tyre
        surface in m/s, loads: normal force of each wheel, gravity: its part along the floor in m/s^2.
        """
        start = np.array(velocity, float)
        start[:2] += np.asarray(gravity, float) * self.dt
        limit = self.mu * np.maximum(loads, 0.0)
        drive = np.zeros((len(limit), 2))
        drive[:, 0] = rim
        jac, inertia = self.jac, self.inertia

        def cost(v):
            slide = jac @ v - drive
            size = np.sqrt((slide * slide).sum(-1) + EPS ** 2)
            d = v - start
            return d @ inertia @ d / 2 + limit @ size, slide, size

        # The cost is strictly convex; its minimum is the velocity at the end of the step
        v = start.copy()
        value, slide, size = cost(v)
        for _ in range(30):
            pull = limit / size
            gradient = inertia @ (v - start) + ((pull[:, None] * slide)[:, None] @ jac)[:, 0].sum(0)
            unit = slide / size[:, None]
            along = (unit[:, None] @ jac)[:, 0]
            hessian = (inertia + (pull[:, None, None] * (jac.transpose(0, 2, 1) @ jac)).sum(0)
                       - (pull[:, None] * along).T @ along)
            step = np.linalg.solve(hessian, gradient)
            descent = gradient @ step
            if descent < 1e-10:
                break
            scale = 1.0
            new = cost(v - step)
            while new[0] > value - 1e-4 * scale * descent and scale > 1e-4:
                scale /= 2
                new = cost(v - scale * step)
            v = v - scale * step
            value, slide, size = new
        return -(limit / size)[:, None] * slide * self.scale


def for_robot(cfg, floor, dt):
    """Tyres of the configured robot; wheel order as robot.WHEELS: front left, rear left, rear right, front right."""
    r, f = cfg['robot'], cfg['floors'][floor]
    total = r['mass'] + 4 * r['wheel_mass']
    a, b = r['half_wheelbase'], r['half_track']
    contacts = np.array([[a, b], [-a, b], [-a, -b], [a, -b]])
    com = np.array(r['center_of_mass']) * r['mass'] / total
    height = com[2] + 4 * r['wheel_mass'] * r['wheel_radius'] / total
    length, width = r['footprint']
    yaw_inertia = r['mass'] * (length ** 2 + width ** 2) / 12 + 4 * r['wheel_mass'] * (a * a + b * b)
    return Tyres(contacts - com[:2], total, yaw_inertia, f['friction'], f['lateral_grip'], dt, height)


def slip_ratio(cfg, floor):
    """Expected true / wheel yaw rate when turning in place, from the equilibrium of the tyre forces."""
    r, k = cfg['robot'], cfg['floors'][floor]['lateral_grip']
    a, b = r['half_wheelbase'], r['half_track']
    return (a + b) * b / (b * b + k * k * a * a)


def steady_slip(cfg, floor, v, w, seconds=1.0):
    """(true / wheel yaw rate, forward speed) that is reached with constant wheel speeds, on a flat floor."""
    r, dt = cfg['robot'], 1.0 / cfg['rates']['physics']
    tyres = for_robot(cfg, floor, dt)
    arm = w * (r['half_wheelbase'] + r['half_track'])
    rim = np.array([v - arm, v - arm, v + arm, v + arm])
    state, f, weight = np.zeros(3), np.zeros((4, 2)), (r['mass'] + 4 * r['wheel_mass']) * 9.81
    inverse = np.linalg.inv(tyres.inertia)
    for _ in range(int(seconds / dt)):
        f = tyres.forces(state, rim, tyres.even_loads(weight, f.sum(0)))
        torque = tyres.arms[:, 0] * f[:, 1] - tyres.arms[:, 1] * f[:, 0]
        state = state + inverse @ [f[:, 0].sum(), f[:, 1].sum(), torque.sum()]
        c, s = np.cos(state[2] * dt), np.sin(state[2] * dt)         # the frame turns with the robot
        state[:2] = c * state[0] + s * state[1], -s * state[0] + c * state[1]
    return state[2] / w, state[0]
