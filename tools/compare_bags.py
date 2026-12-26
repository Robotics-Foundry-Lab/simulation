#!/usr/bin/env python3
"""Compare recordings, e.g. of the real robot and of the simulation (phase 7 of the plan).

    python3 tools/compare_bags.py REAL_BAG SIM_BAG [--json results/compare.json]

Prints for each bag: rates, missing lidar rays and ToF zones, noise while standing still, slip ratio, distance.
Runs in the sim-ros container. Topics that a bag does not contain are left out.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

SCANS, POINTS = ('/scan_raw', '/scan'), '/pointcloud'
GYRO, ACCEL, WHEELS = '/camera0/gyro/sample', '/camera0/accel/sample', '/odom_wheel'
FILTERED = '/odometry/filtered'


def read(path, wanted):
    """{topic: [message, ...]} of the wanted topics."""
    path = Path(path)
    storage = 'mcap' if path.suffix == '.mcap' or list(path.glob('*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in wanted if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    out = {t: [] for t in wanted}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        out[topic].append(deserialize_message(data, get_message(types[topic])))
    return {t: m for t, m in out.items() if m}


def times(messages):
    return np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in messages])


def still_periods(t, speed, turn, least=3.0):
    """Masks of the longest time without motion."""
    moving = (np.abs(speed) > 0.005) | (np.abs(turn) > 0.01)
    best, begin = (0, 0), None
    for i, m in enumerate(np.append(moving, True)):
        if not m and begin is None:
            begin = i
        elif m and begin is not None:
            if t[i - 1] - t[begin] > t[best[1]] - t[best[0]]:
                best = (begin, i - 1)
            begin = None
    a, b = t[best[0]], t[best[1]]
    return (a + 0.5, b - 0.2) if b - a > least else None


def noise(values):
    """Median over all rays of the standard deviation over time; rays that are sometimes missing are left out."""
    good = np.isfinite(values).all(0)
    return float(np.median(values[:, good].std(0))) if good.any() and len(values) > 5 else None


def summary(bag):
    out, still = {}, None
    for topic, messages in bag.items():
        t = times(messages)
        if len(t) > 2:
            out[f'{topic} Hz'] = float((len(t) - 1) / (t[-1] - t[0]))
    if WHEELS in bag:
        t = times(bag[WHEELS])
        v = np.array([m.twist.twist.linear.x for m in bag[WHEELS]])
        w = np.array([m.twist.twist.angular.z for m in bag[WHEELS]])
        still = still_periods(t, v, w)
        out['driving time s'] = float(np.diff(t)[np.abs(v[1:]) > 0.02].sum())
        out['still for s'] = None if still is None else float(still[1] - still[0])
        if GYRO in bag and ACCEL in bag:
            # Yaw rate = turn rate about the vertical, which the accelerometer knows
            a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]
                          for m in bag[ACCEL]])
            up = np.median(a, 0) / np.linalg.norm(np.median(a, 0))
            gt = times(bag[GYRO])
            g = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
                          for m in bag[GYRO]])
            if still:
                quiet = (gt > still[0]) & (gt < still[1])
                out['gyro noise rad/s'] = float(g[quiet].std(0).max())
                at = times(bag[ACCEL])
                out['accelerometer noise m/s^2'] = float(a[(at > still[0]) & (at < still[1])].std(0).max())
                g = g - g[quiet].mean(0)
            out['camera tilt deg'] = math.degrees(math.atan2(up[2], -up[1]))
            yaw = np.interp(t, gt, np.convolve(g @ up, np.ones(9) / 9, 'same'))
            # motor_control already multiplied the wheel yaw rate by 0.8
            for name, part in (('in place', (np.abs(w) > 0.3) & (np.abs(v) < 0.03)),
                               ('in curves', (np.abs(w) > 0.3) & (np.abs(v) > 0.1))):
                if part.sum() > 25:
                    out[f'slip ratio {name}'] = float(0.8 * (yaw[part] @ w[part]) / (w[part] @ w[part]))
    scan = next((s for s in SCANS if s in bag), None)
    if scan:
        ranges = np.array([m.ranges for m in bag[scan]], float)
        out['lidar rays without return'] = float((~np.isfinite(ranges)).mean())
        if still:
            t = times(bag[scan])
            r = ranges[(t > still[0]) & (t < still[1])]
            if len(r):
                middle = np.median(r, 0)
                for low, high in ((0.15, 0.5), (0.5, 1), (1, 2), (2, 4)):
                    part = (middle >= low) & (middle < high)
                    out[f'lidar noise at {low}-{high} m'] = noise(r[:, part]) if part.sum() > 5 else None
    if POINTS in bag:
        z = np.array([np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)[:, 8:12].copy()
                      .view(np.float32)[:, 0] for m in bag[POINTS]])
        out['ToF zones without return'] = float(np.isnan(z).mean())
        if still:
            t = times(bag[POINTS])
            out['ToF noise m'] = noise(z[(t > still[0]) & (t < still[1])])
    if FILTERED in bag:
        p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y] for m in bag[FILTERED]])
        step = np.linalg.norm(np.diff(p, axis=0), axis=1)
        out['distance m'], out['largest EKF jump m'] = float(step.sum()), float(step.max())
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('bags', nargs='+')
    parser.add_argument('--json')
    args = parser.parse_args()
    results = [summary(read(b, (*SCANS, POINTS, GYRO, ACCEL, WHEELS, FILTERED))) for b in args.bags]
    names = list(dict.fromkeys(k for r in results for k in r))
    print(f'{"":36}' + ''.join(f'{Path(b).name[-20:]:>22}' for b in args.bags))
    for n in names:
        print(f'{n:36}' + ''.join(f'{"-" if r.get(n) is None else format(r[n], ".4g"):>22}' for r in results))
    if args.json:
        Path(args.json).write_text(json.dumps(dict(zip(args.bags, results)), indent=1))


if __name__ == '__main__':
    main()
