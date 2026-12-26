#!/usr/bin/env python3
"""Compare cuVSLAM and the EKF with the ground truth while the robot drives; also reports nvblox' output rate.

    python3 tools/check_vslam.py [--duration 60] [--json results/vslam.json]      (duration in simulated seconds)

Runs in the navigation container next to tools/run_goals.py, until --duration, Ctrl-C or SIGTERM. All rates are
in simulated time. tools/run_scenario.sh starts it for the profile "full".
"""

import argparse
import json
import math
import signal

from nav_msgs.msg import Odometry
import numpy as np
from nvblox_msgs.msg import DistanceMapSlice
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return [stamp(msg), p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)),
            msg.twist.twist.linear.x, msg.twist.twist.angular.z]


class Recorder(Node):

    def __init__(self):
        super().__init__('check_vslam', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.data = {'truth': [], 'vslam': [], 'ekf': [], 'slices': []}
        for name, topic in (('truth', '/sim/ground_truth/odom'), ('vslam', '/visual_slam/tracking/odometry'),
                            ('ekf', '/odometry/filtered')):
            self.create_subscription(Odometry, topic, lambda m, n=name: self.data[n].append(pose(m)),
                                     qos_profile_sensor_data)
        self.create_subscription(DistanceMapSlice, '/nvblox_node/static_map_slice',
                                 lambda m: self.data['slices'].append(stamp(m)), qos_profile_sensor_data)


def score(estimate, truth):
    """Rate, gaps and error relative to the first common pose."""
    e, g = np.array(estimate), np.array(truth)
    e = e[(e[:, 0] >= g[0, 0]) & (e[:, 0] <= g[-1, 0])]
    g[:, 3] = np.unwrap(g[:, 3])
    at = np.column_stack([np.interp(e[:, 0], g[:, 0], g[:, i]) for i in range(6)])

    def relative(p):
        yaw = np.unwrap(p[:, 3]) - p[0, 3]
        d, c, s = p[:, 1:3] - p[0, 1:3], math.cos(p[0, 3]), math.sin(p[0, 3])
        return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], yaw])
    re, rt = relative(e), relative(at)
    error = np.hypot(*(re - rt)[:, :2].T)
    distance = float(np.hypot(*np.diff(at[:, 1:3], axis=0).T).sum())
    dt = np.diff(e[:, 0])
    return {'rate': len(dt) / (e[-1, 0] - e[0, 0]), 'longest gap s': float(dt.max()),
            'gaps over 0.1 s': int((dt > 0.1).sum()), 'distance m': distance,
            'end error m': float(error[-1]), 'max error m': float(error.max()),
            'end error %': 100 * float(error[-1]) / distance if distance > 0.5 else None,
            'end yaw error deg': math.degrees((re - rt)[-1, 2]),
            'speed error rms m/s': float(np.sqrt(np.mean((e[:, 4] - at[:, 4]) ** 2))),
            'yaw rate error rms rad/s': float(np.sqrt(np.mean((e[:, 5] - at[:, 5]) ** 2)))}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=math.inf)
    parser.add_argument('--json')
    parser.add_argument('--raw', help='npz file for the poses [s, x, y, yaw, speed, yaw rate]')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopped = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stopped.append(True))
    node = Recorder()
    d = node.data
    while not stopped and not (d['truth'] and d['truth'][-1][0] - d['truth'][0][0] >= args.duration):
        rclpy.spin_once(node, timeout_sec=1.0)
    if len(d['truth']) < 10:
        raise SystemExit('No ground truth on /sim/ground_truth/odom')
    result = {name: score(d[name], d['truth']) if len(d[name]) > 10 else 'no data' for name in ('vslam', 'ekf')}
    result['nvblox slices per s'] = len(d['slices']) / max(d['truth'][-1][0] - d['truth'][0][0], 1e-3)
    print(json.dumps(result, indent=1))
    if args.raw:
        np.savez(args.raw, **{k: np.array(v) for k, v in d.items()})
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(result, f, indent=1)


if __name__ == '__main__':
    main()
