#!/usr/bin/env python3
"""Small simulator without GPU and physics: same /sim/... topics as Isaac Sim, for testing the ROS side.

The robot moves exactly as the wheels say, times a fixed slip ratio, and drives through obstacles. Lidar
and ToF are exact raycasts at the shapes of the world. Camera images are one still frame per start: good
for checking topics, rates and formats, useless for cuVSLAM and nvblox.

    python3 tools/mock_sim.py --world calib --profile base [--speed 1.0] [--duration 30]
"""

import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'sim'))
from geometry import raycast  # noqa: E402
from ros_io import RosIO  # noqa: E402
import simconfig  # noqa: E402
import worlds  # noqa: E402

G = 9.81
LEFT, RIGHT = ('front_left', 'rear_left'), ('rear_right', 'front_right')


def antenna(cfg, pose):
    a = cfg['antenna']
    angle = math.radians(a['angle_deg'])
    x, y, _ = (pose @ simconfig.sensor_poses(cfg)['laser']
               @ [a['distance'] * math.cos(angle), a['distance'] * math.sin(angle), 0, 1])[:3]
    return worlds.cylinder('antenna', x, y, a['z'][0], a['diameter'], a['z'][1] - a['z'][0])


class MockSim:

    def __init__(self, cfg, world, slip=0.78):
        self.cfg, self.world, self.slip = cfg, world, slip
        self.x, self.y, self.yaw = world.start
        self.v = self.w = 0.0
        self.wheels = {n: 0.0 for n in LEFT + RIGHT}
        self.poses = simconfig.sensor_poses(cfg)
        self.tof_dirs = simconfig.tof_rays(cfg)

    def base(self):
        return simconfig.pose([self.x, self.y, 0], simconfig.rpy_matrix(0, 0, self.yaw))

    def step(self, dt, command):
        r = self.cfg['robot']
        for n in self.wheels:                           # speed controller with 50 ms time constant
            self.wheels[n] += (command.get(n, 0.0) - self.wheels[n]) * min(1.0, dt / 0.05)
        left, right = (sum(self.wheels[n] for n in s) / 2 * r['wheel_radius'] for s in (LEFT, RIGHT))
        self.v = (left + right) / 2
        self.w = (right - left) / 2 / (r['half_wheelbase'] + r['half_track']) * self.slip
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.w * dt

    def imu(self):
        rot = self.poses['imu'][:3, :3]
        return rot.T @ [0, self.v * self.w, G], rot.T @ [0, 0, self.w]

    def scan(self):
        lidar = self.cfg['lidar']
        base, n = self.base(), lidar['rays']
        pose = base @ self.poses['laser']
        angle = -math.pi + np.arange(n) * 2 * math.pi / n
        dirs = np.stack([np.cos(angle), np.sin(angle), np.zeros(n)], -1) @ pose[:3, :3].T
        prims = [*self.world.prims, antenna(self.cfg, base)]
        return -math.pi, 2 * math.pi / n, raycast(pose[:3, 3], dirs, prims, True, lidar['near'], lidar['far'])

    def tof(self):
        pose = self.base() @ self.poses['tof_frame']
        t = raycast(pose[:3, 3], self.tof_dirs @ pose[:3, :3].T, self.world.prims, True,
                    self.cfg['tof']['near'], self.cfg['tof']['far'] * 1.5)
        return (t * self.tof_dirs[..., 2]).astype(np.float32)

    def camera(self, name):
        """(depth along the optical axis, grey) of infra1, infra2 or color."""
        k = simconfig.intrinsics(self.cfg, 'color' if name == 'color' else 'infra')
        u, v = np.meshgrid(np.arange(k['width']), np.arange(k['height']))
        d = np.stack([(u - k['cx']) / k['fx'], (v - k['cy']) / k['fy'], np.ones_like(u, float)], -1)
        length = np.linalg.norm(d, axis=-1)
        pose = self.base() @ self.poses[name]
        t = raycast(pose[:3, 3], (d / length[..., None]) @ pose[:3, :3].T, self.world.prims, True,
                    self.cfg['camera']['near'], self.cfg['camera']['far'])
        z = (t / length).astype(np.float32)
        return z, np.where(np.isfinite(z), 30 + 200 / (1 + np.nan_to_num(z, posinf=0)), 0).astype(np.uint8)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--world', default='calib', choices=[w for w in worlds.WORLDS])
    parser.add_argument('--map')
    parser.add_argument('--scene')
    parser.add_argument('--profile', default='base')
    parser.add_argument('--speed', type=float, default=1.0, help='simulated time / real time')
    parser.add_argument('--duration', type=float, default=0.0, help='s of simulated time, 0 = endless')
    parser.add_argument('--slip', type=float, default=0.78)
    args = parser.parse_args()
    cfg = simconfig.load_config(args.profile)
    options = {'map_yaml': args.map, 'scene_json': args.scene} if args.world == 'flat' else {}
    sim = MockSim(cfg, worlds.make_world(args.world, **options), args.slip)
    ros, rates, on = RosIO(cfg, 'mock_sim'), cfg['rates'], set(cfg['sensors'])
    hz = rates['physics']
    stills = {}
    if 'depth' in on:
        stills['depth'] = sim.camera('infra1')[0]
    if 'infra' in on:
        stills['infra_1'], stills['infra_2'] = sim.camera('infra1')[1], sim.camera('infra2')[1]
    if 'color' in on:
        stills['color'] = np.repeat(sim.camera('color')[1][..., None], 3, -1)
    ros.node.get_logger().info(f'Mock simulator: world {args.world}, sensors {", ".join(cfg["sensors"])}')
    step, start = 0, time.monotonic()
    offset = hz // rates['render']                       # depth one render frame after infra
    try:
        while not args.duration or step < args.duration * hz:
            t = step / hz
            ros.spin_once()
            sim.step(1 / hz, ros.wheel_command(t))
            ros.clock(t)
            ros.joint_states(t, sim.wheels)
            if 'imu' in on:
                ros.imu(t, *sim.imu())
            if step % (hz // 60) == 0:
                ros.ground_truth(t, [sim.x, sim.y, 0], [math.cos(sim.yaw / 2), 0, 0, math.sin(sim.yaw / 2)],
                                 [sim.v, 0, 0], [0, 0, sim.w])
            if 'lidar' in on and step % (hz // rates['lidar']) == 0:
                ros.scan(t, *sim.scan())
            if 'tof' in on and step % rates['tof_every_n_steps'] == 0:
                ros.image(t, 'tof_hits', '32FC1', sim.tof())
            for name, image in stills.items():
                every = hz // rates['color' if name == 'color' else 'depth' if name == 'depth' else 'infra']
                if step % every == (offset if name == 'depth' else 0):
                    ros.image(t, name, {'depth': '32FC1', 'color': 'rgb8'}.get(name, 'mono8'), image)
            step += 1
            delay = start + step / hz / args.speed - time.monotonic()
            if delay > 0:
                time.sleep(delay)
    except KeyboardInterrupt:
        pass
    wall = time.monotonic() - start
    print(f'{step / hz:.1f} s simulated, real-time factor {step / hz / wall:.2f}, '
          f'{ros.dropped} images dropped')
    ros.close()


if __name__ == '__main__':
    main()
