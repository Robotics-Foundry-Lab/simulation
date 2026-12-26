"""Takes the place of RosIO without ROS: keeps everything in memory and writes one .npz file.

For checking the simulator alone (tools/check_isaac.py), also on Windows. Drives a fixed program of
(seconds, v, w) with the formulas of motor_control.
"""

import math

import numpy as np


class Recorder:

    def __init__(self, cfg, path, program=()):
        self.cfg, self.path, self.program = cfg, path, list(program)
        self.data = {}
        self.dropped = 0
        self.now = 0.0

    def _keep(self, name, t, value):
        times, values = self.data.setdefault(name, ([], []))
        times.append(t)
        values.append(np.array(value))

    def wheel_command(self, now, timeout=0.5):
        r, begin = self.cfg['robot'], 0.0
        for seconds, v, w in self.program:
            if now < begin + seconds:
                arm = w * (r['half_wheelbase'] + r['half_track'])
                left, right = (v - arm) / r['wheel_radius'], (v + arm) / r['wheel_radius']
                return {'front_left': left, 'rear_left': left, 'rear_right': right, 'front_right': right}
            begin += seconds
        return {}

    def spin_once(self):
        pass

    def clock(self, t):
        self.now = t

    def joint_states(self, t, velocities, positions=None):
        self._keep('wheels', t, [velocities[n] for n in ('front_left', 'rear_left', 'rear_right', 'front_right')])

    def imu(self, t, accel, gyro):
        self._keep('imu', t, [*accel, *gyro])

    def ground_truth(self, t, position, quat_wxyz, linear, angular):
        w, x, y, z = quat_wxyz
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self._keep('truth', t, [*position, yaw, *linear, *angular])

    def scan(self, t, angle_min, angle_increment, ranges):
        self._keep('scan', t, ranges)

    def image(self, t, name, encoding, pixels):
        # Camera images only twice per second: they would fill the memory
        if name == 'tof_hits' or not self.data.get(name) or t - self.data[name][0][-1] > 0.45:
            self._keep(name, t, pixels)
        self._keep(f'{name}_seen', t, 0)

    def close(self):
        out = {}
        for name, (times, values) in self.data.items():
            out[f'{name}_t'], out[name] = np.array(times), np.array(values)
        np.savez_compressed(self.path, **out)
        print(f'Recorded to {self.path}: ' + ', '.join(f'{n} {len(v[0])}' for n, v in self.data.items()))
