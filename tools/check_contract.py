#!/usr/bin/env python3
"""Compare the running sensors with config/contract.yaml: type, frame, format, rate and QoS.

    python3 tools/check_contract.py --profile base          in simulation
    python3 tools/check_contract.py --profile full --real   on the robot; run it there first: if it
                                                            fails, the contract is wrong
Rates come from the header stamps, so they are in simulated time and a slow PC does not matter.
Exit code 0 = everything as expected.
"""

import argparse
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path(__file__).resolve().parent.parent


class Checker(Node):

    def __init__(self, contract, sensors, real):
        super().__init__('check_contract')
        self.topics = {}
        for name, want in contract['topics'].items():
            if set(want['sensors']) & sensors:
                self.topics[name] = {**want, **(want.get('real', {}) if real else {})}
        self.stamps = {n: [] for n in self.topics}
        self.arrived = {n: [] for n in self.topics}
        self.first = {}
        self.parent = {}
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, want in self.topics.items():
            self.create_subscription(get_message(want['type']), name,
                                     lambda msg, n=name: self.on_message(n, msg), qos)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf, QoSProfile(
            depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_message(self, name, msg):
        self.first.setdefault(name, msg)
        stamp = msg.clock if hasattr(msg, 'clock') else msg.header.stamp
        self.stamps[name].append(stamp.sec + stamp.nanosec * 1e-9)
        self.arrived[name].append(time.monotonic())

    def on_tf(self, msg):
        for t in msg.transforms:
            self.parent[t.child_frame_id] = t.header.frame_id

    def problems(self, name):
        want, stamps, msg = self.topics[name], self.stamps[name], self.first.get(name)
        found = []
        publishers = self.get_publishers_info_by_topic(name)
        types = {p.topic_type for p in publishers}
        if types - {want['type']}:
            found.append(f'type {", ".join(types)}, expected {want["type"]}')
        if len(publishers) > 1:
            found.append(f'{len(publishers)} publishers')
        if msg is None:
            return found + ['no message']
        if 'reliability' in want:
            got = {p.qos_profile.reliability.name.lower() for p in publishers}
            if got != {want['reliability']}:
                found.append(f'QoS {"/".join(got)}, expected {want["reliability"]}')
        if 'frame' in want and msg.header.frame_id != want['frame']:
            found.append(f'frame {msg.header.frame_id!r}, expected {want["frame"]!r}')
        for field, value in want.get('fields', {}).items():
            got = getattr(msg, field)
            same = math.isclose(got, value, rel_tol=1e-3) if isinstance(value, float) else got == value
            if not same:
                found.append(f'{field} = {got}, expected {value}')
        for field, n in want.get('length', {}).items():
            if len(getattr(msg, field)) != n:
                found.append(f'{len(getattr(msg, field))} {field}, expected {n}')
        if 'points' in want:
            got = [(f.name, f.datatype) for f in msg.fields]
            if got != [(n, 7) for n in want['points']]:
                found.append(f'point fields {got}')
        if any(b < a for a, b in zip(stamps, stamps[1:])):
            found.append('stamps go backwards')
        if 'rate' in want:
            rate = self.rate(name)
            low, high = want['rate']
            if rate is None or not low <= rate <= high:
                found.append(f'{rate or 0:.1f} Hz, expected {low}-{high}')
        return found

    def rate(self, name):
        s = (self.arrived if self.topics[name].get('real_time') else self.stamps)[name]
        return (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else None

    def missing_transforms(self, frames):
        missing = []
        for frame in frames:
            f = frame
            while f in self.parent and f != 'camera0_link':
                f = self.parent[f]
            if f != 'camera0_link':
                missing.append(frame)
        return missing


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--profile', default='base')
    parser.add_argument('--real', action='store_true', help='on the robot: its own rates, no /clock')
    parser.add_argument('--no-wheels', action='store_true', help='without /odom_wheel and /wheel_states')
    parser.add_argument('--seconds', type=float, default=10.0, help='real time to listen')
    args = parser.parse_args()
    contract = yaml.safe_load((ROOT / 'config' / 'contract.yaml').read_text())
    sensors = set(yaml.safe_load((ROOT / 'config/profiles' / f'{args.profile}.yaml').read_text())['sensors'])
    sensors |= (set() if args.no_wheels else {'wheels'}) | (set() if args.real else {'clock'})
    rclpy.init()
    node = Checker(contract, sensors, args.real)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)
    failed = 0
    for name in node.topics:
        problems = node.problems(name)
        failed += bool(problems)
        rate = node.rate(name)
        print(f'{"FAIL" if problems else "ok  "} {name}  {f"{rate:.1f} Hz" if rate else ""}'
              + ''.join(f'\n       {p}' for p in problems))
    missing = node.missing_transforms(contract['transforms'])
    failed += bool(missing)
    print(f'FAIL /tf_static: not below camera0_link: {", ".join(missing)}' if missing else 'ok   /tf_static')
    node.destroy_node()
    rclpy.shutdown()
    print(f'{failed} of {len(node.topics) + 1} checks failed' if failed else 'Contract fulfilled')
    sys.exit(bool(failed))


if __name__ == '__main__':
    main()
