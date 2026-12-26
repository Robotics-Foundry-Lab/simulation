#!/usr/bin/env python3
"""Drive straight and turn in place, compare the ground truth with the wheel odometry (section 3.3).

    python3 tools/measure_drive.py [--json results/drive.json]

Sends /cmd_vel_mux itself, so nothing else may drive. Slip ratio = true yaw rate / yaw rate that the
wheels suggest before the slip correction of motor_control. Needs about 25 s of simulated time and 2 m
of free floor in front of the robot. Exit code 0 = within the limits of the plan.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
import yaml

ROOT = Path(__file__).resolve().parent.parent
SETTLE = 1.0            # s until a speed is steady


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Measure(Node):

    def __init__(self):
        super().__init__('measure_drive')
        self.now = None
        self.truth, self.odom = [], []
        self.pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', lambda m: self.keep(self.truth, m), 50)
        self.create_subscription(Odometry, '/odom_wheel', lambda m: self.keep(self.odom, m), 50)

    def on_clock(self, msg):
        self.now = msg.clock.sec + msg.clock.nanosec * 1e-9

    @staticmethod
    def keep(store, m):
        p = m.pose.pose
        store.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                      yaw_of(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def drive(self, v, w, seconds, send=True):
        """Return the samples of the steady part: (truth, odom)."""
        deadline = time.monotonic() + 120
        while self.now is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > deadline:
                raise RuntimeError('No /clock')
        begin, sent = self.now, -1.0
        self.truth.clear()
        self.odom.clear()
        while self.now - begin < seconds:
            if time.monotonic() > deadline:
                raise RuntimeError('The simulation does not advance')
            if send and time.monotonic() - sent > 0.05:
                msg = Twist()
                msg.linear.x, msg.angular.z = float(v), float(w)
                self.pub.publish(msg)
                sent = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.02)
        steady = [[s for s in store if s[0] > begin + SETTLE] for store in (self.truth, self.odom)]
        if min(map(len, steady)) < 10:
            raise RuntimeError(f'Too little data: {len(steady[0])} x ground truth, {len(steady[1])} x odometry')
        return steady


def turned(samples):
    total = 0.0
    for a, b in zip(samples, samples[1:]):
        total += math.remainder(b[3] - a[3], 2 * math.pi)
    return total / (samples[-1][0] - samples[0][0])


def mean(samples, i):
    return sum(s[i] for s in samples) / len(samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--json', help='write the result to this file')
    parser.add_argument('--slip', type=float, nargs=2, default=[0.75, 0.82], metavar=('MIN', 'MAX'))
    args = parser.parse_args()
    correction = yaml.safe_load((ROOT / 'config/physics.yaml').read_text())['motor']['odometry_yaw_slip']
    rclpy.init()
    node = Measure()
    wall, result, ok = time.monotonic(), {'straight': [], 'turn': []}, True
    node.drive(0, 0, 1.5)
    begin = node.now
    for v in (0.3, -0.3, 0.5, -0.5):
        truth, odom = node.drive(v, 0, 3.0)
        dist = math.hypot(truth[-1][1] - truth[0][1], truth[-1][2] - truth[0][2])
        speed, seen = math.copysign(dist / (truth[-1][0] - truth[0][0]), v), mean(odom, 4)
        error = seen / speed - 1 if abs(speed) > 0.01 else math.inf
        good = abs(error) < 0.02
        ok &= good
        result['straight'].append({'command': v, 'true': speed, 'odometry': seen, 'error': error})
        print(f'{"ok  " if good else "FAIL"} {v:+.1f} m/s: true {speed:+.3f}, wheel odometry {seen:+.3f} '
              f'({100 * error:+.1f} %)')
        node.drive(0, 0, 1.2)
    for w in (0.5, -0.5, 1.0, 2.0):
        truth, odom = node.drive(0, w, 3.0)
        rate, wheels = turned(truth), mean(odom, 5) / correction
        slip = rate / wheels if abs(wheels) > 0.01 else math.nan
        good = args.slip[0] <= slip <= args.slip[1]
        ok &= good
        result['turn'].append({'command': w, 'true': rate, 'wheels': wheels, 'slip': slip})
        print(f'{"ok  " if good else "FAIL"} {w:+.1f} rad/s: true {rate:+.3f}, wheels {wheels:+.3f}, slip ratio {slip:.3f}')
        node.drive(0, 0, 1.2)
    node.drive(0.3, 0, 1.5)
    truth, _ = node.drive(0, 0, 3.0, send=False)          # commands stop: motor_control has to brake
    stopped = abs(truth[-1][4]) < 0.01
    ok &= stopped
    print(f'{"ok  " if stopped else "FAIL"} stops when the commands stop ({truth[-1][4]:+.3f} m/s)')
    result.update(stops=stopped, ok=ok, real_time_factor=(node.now - begin) / (time.monotonic() - wall))
    print(f'Real-time factor {result["real_time_factor"]:.2f}')
    if args.json:
        Path(args.json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json).write_text(json.dumps(result, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(not ok)


if __name__ == '__main__':
    main()
