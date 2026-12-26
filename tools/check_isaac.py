#!/usr/bin/env python3
"""Check a recording of the simulator against exact geometry. Needs no ROS and no Isaac Sim.

    run_sim.py --world calib --profile full --record results/check.npz --duration 11 \
        --drive "2,0,0 3,0.4,0 1,0,0 3,0,1 2,0,0"
    python tools/check_isaac.py results/check.npz --world calib --profile full

Lidar, ToF and depth are compared with rays cast into the primitives of the world while the robot stands
still; IMU with gravity and the true turn rate; the drive with the wheel speeds.
"""

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'sim'))
import geometry  # noqa: E402
import simconfig  # noqa: E402
import worlds  # noqa: E402


class Check:

    def __init__(self):
        self.rows = {}
        self.failed = []

    def add(self, name, value, ok=None, limit=''):
        self.rows[name] = value
        text = f'{value:.4g}' if isinstance(value, float) else str(value)
        print(f'{"     " if ok is None else "ok   " if ok else "FAIL "}{name}: {text}{f"  ({limit})" if limit else ""}')
        if ok is False:
            self.failed.append(name)


def compare(out, name, measured, exact, limit, far):
    """Median and 95 % error where both see something, share of rays where only one of them does."""
    seen, expected = np.isfinite(measured) & (measured > 0), np.isfinite(exact) & (exact < far)
    both = seen & expected
    error = np.abs(measured[both] - exact[both])
    out.add(f'{name} median error m', float(np.median(error)), bool(np.median(error) < limit), f'< {limit}')
    out.add(f'{name} 95 % error m', float(np.percentile(error, 95)))
    disagree = float((seen != expected).mean())
    out.add(f'{name} hit/no hit differs', disagree, disagree < 0.03, '< 0.03')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('recording')
    p.add_argument('--world', default='calib')
    p.add_argument('--profile', default='base')
    p.add_argument('--tilt', type=float, help='if the simulator was started with another camera tilt')
    p.add_argument('--slip', nargs=2, type=float, metavar=('MIN', 'MAX'), help='allowed slip ratio')
    p.add_argument('--json')
    args = p.parse_args()
    cfg = simconfig.load_config(args.profile, {'camera': {'tilt_deg': args.tilt}} if args.tilt is not None else None)
    prims = worlds.make_world(args.world).prims
    poses, d, out = simconfig.sensor_poses(cfg), np.load(args.recording), Check()
    truth_t, truth, wheels = d['truth_t'], d['truth'], d['wheels']
    robot, r = cfg['robot'], cfg['robot']['wheel_radius']

    def pose_at(t):
        i = min(np.searchsorted(truth_t, t), len(truth_t) - 1)
        x, y, z, yaw = truth[i, :4]
        return simconfig.pose([x, y, z], simconfig.rpy_matrix(0, 0, yaw))

    def still(t, before=0.25):
        part = truth[(truth_t >= t - before) & (truth_t <= t + 0.05)]
        return len(part) > 5 and np.abs(part[:, 4:7]).max() < 0.01 and np.abs(part[:, 9]).max() < 0.01

    out.add('height of base_link m', float(np.median(truth[-30:, 2])), bool(abs(np.median(truth[-30:, 2])) < 0.002),
            '< 0.002')

    def rays(name, sensor, directions, scale, limit, far, near=0.0, extra=()):
        times = [i for i, t in enumerate(d[f'{name}_t']) if still(t)]
        if not times:
            out.add(f'{name} while standing', 0, False, 'no data')
            return
        measured, exact = [], []
        for i in times[1:: max(1, len(times) // 6)] or times:
            m = pose_at(d[f'{name}_t'][i]) @ sensor
            exact.append(geometry.raycast(m[:3, 3], directions @ m[:3, :3].T, prims, near=near) * scale)
            measured.append(d[name][i])
        compare(out, name, np.array(measured), np.array(exact), limit, far)

    if 'scan' in d:
        n = cfg['lidar']['rays']
        a = -np.pi + np.arange(n) * 2 * np.pi / n
        directions = np.stack([np.cos(a), np.sin(a), np.zeros(n)], -1)
        antenna = np.abs(np.degrees(a) - cfg['antenna']['angle_deg']) < 6
        scans = d['scan'].copy()
        hits = [np.degrees(a[antenna & (s < 0.12)]) for s in scans]
        hits = [h for h in hits if len(h)]
        out.add('antenna seen in scans', len(hits) / len(scans), len(hits) > 0.9 * len(scans), '> 0.9')
        if hits:
            out.add('antenna from deg', float(np.median([h.min() for h in hits])))
            out.add('antenna to deg', float(np.median([h.max() for h in hits])))
        keep = ~antenna
        full, d = d, dict(d)
        d['scan'] = scans[:, keep]
        rays('scan', poses['laser'], directions[keep], 1.0, 0.01, cfg['lidar']['far'])
        gaps = np.diff(full['scan_t'])
        out.add('scan period s', float(np.median(gaps)), bool(np.abs(gaps - 0.1).max() < 0.02), '0.1')
    if 'tof_hits' in d:
        directions = simconfig.tof_rays(cfg)
        rays('tof_hits', poses['tof_frame'], directions, directions[..., 2], 0.003, cfg['tof']['far'],
             near=cfg['tof']['near'])
    if 'depth' in d:
        k = simconfig.intrinsics(cfg, 'infra')
        v, u = np.mgrid[4:k['height']:16, 4:k['width']:16]
        directions = np.stack([(u + 0.5 - k['cx']) / k['fx'], (v + 0.5 - k['cy']) / k['fy'], np.ones(u.shape)], -1)
        norm = np.linalg.norm(directions, axis=-1)
        d = dict(d)
        d['depth'] = d['depth'][:, 4::16, 4::16]
        rays('depth', poses['infra1'], directions / norm[..., None], 1 / norm, 0.01, 20.0)
    for name, hz in (('infra_1', 'infra'), ('infra_2', 'infra'), ('depth', 'depth'), ('color', 'color')):
        if f'{name}_seen_t' in d:
            gaps = np.diff(d[f'{name}_seen_t'])
            out.add(f'{name} rate Hz', float(1 / gaps.mean()), bool(abs(1 / gaps.mean() - cfg['rates'][hz]) < 0.5),
                    str(cfg['rates'][hz]))
            if name in ('infra_1', 'infra_2', 'color'):
                out.add(f'{name} mean brightness', float(d[name].mean()), bool(20 < d[name].mean() < 235), '20-235')

    if 'imu' in d:
        t, imu = d['imu_t'], d['imu']
        quiet = np.array([still(x, 0.4) for x in t[::9]]).repeat(9)[:len(t)]
        rot = poses['imu'][:3, :3]
        expected = rot.T @ [0, 0, 9.81]
        mean, std = imu[quiet, :3].mean(0), imu[quiet, :3].std(0)
        out.add('accelerometer m/s^2', [round(float(v), 3) for v in mean],
                bool(np.abs(mean - expected).max() < 0.05), f'expected {np.round(expected, 3).tolist()}')
        out.add('accelerometer std', float(std.max()), bool(std.max() < 0.06), '< 0.06')
        yaw_rate = (imu[:, 3:] @ rot.T)[:, 2]
        true = np.interp(t, truth_t, truth[:, 9])
        moving = np.abs(true) > 0.2
        if moving.any():
            ratio = float(np.median(yaw_rate[moving] / true[moving]))
            out.add('gyro / true yaw rate', ratio, abs(ratio - 1) < 0.02, '1')

    # Drive: only the steady part of each motion
    w = np.stack([np.interp(truth_t, d['wheels_t'], wheels[:, i]) for i in range(4)], -1)
    left, right = w[:, :2].mean(1) * r, w[:, 2:].mean(1) * r
    v, turn = (left + right) / 2, (right - left) / 2 / (robot['half_wheelbase'] + robot['half_track'])
    straight = (np.abs(v) > 0.1) & (np.abs(turn) < 0.05)
    spot = (np.abs(turn) > 0.2) & (np.abs(v) < 0.05)
    for name, part, value in (('straight', straight, truth[:, 4]), ('spot', spot, truth[:, 9])):
        edge = np.flatnonzero(part)
        if len(edge) < 40:
            continue
        steady = edge[len(edge) // 3: -5]
        if name == 'straight':
            error = float(value[steady].mean() / v[steady].mean() - 1)
            out.add('straight: speed error', error, abs(error) < 0.02, '< 0.02')
        else:
            slip = float(value[steady].mean() / turn[steady].mean())
            ok = None if not args.slip else args.slip[0] <= slip <= args.slip[1]
            out.add('spot: slip ratio', slip, ok, 'true / wheel yaw rate')
            out.add('spot: true yaw rate rad/s', float(value[steady].mean()))
    if args.json:
        Path(args.json).write_text(json.dumps({'failed': out.failed, **out.rows}, indent=1))
    print('FAILED: ' + ', '.join(out.failed) if out.failed else 'All checks passed')
    sys.exit(bool(out.failed))


if __name__ == '__main__':
    main()
