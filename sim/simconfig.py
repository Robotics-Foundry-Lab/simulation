"""Loads config/ and the sensor poses from the robot's URDF. No Isaac Sim and no ROS in here."""

import copy
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent


def merge(base: dict, extra: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in (extra or {}).items():
        out[key] = merge(out[key], value) if isinstance(value, dict) and isinstance(out.get(key), dict) else value
    return out


def load_yaml(path) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}


def load_config(profile: str = 'base', overrides: dict = None) -> dict:
    """sensors.yaml + physics.yaml + the profile; 'sensors' is the list of active sensors."""
    prof = load_yaml(ROOT / 'config' / 'profiles' / f'{profile}.yaml')
    cfg = merge(load_yaml(ROOT / 'config' / 'sensors.yaml'), load_yaml(ROOT / 'config' / 'physics.yaml'))
    cfg = merge(merge(cfg, prof.get('overrides')), overrides)
    cfg['sensors'] = list((overrides or {}).get('sensors', prof['sensors']))
    cfg['profile'] = profile
    return cfg


def robot_repos() -> Path:
    """Folder with the robot's repositories next to this one (ROBOT_WS overrides it)."""
    return Path(os.environ.get('ROBOT_WS', ROOT.parent))


def rpy_matrix(roll, pitch, yaw) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def pose(xyz, rot) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rot, xyz
    return t


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(m) -> tuple:
    """Return (w, x, y, z)."""
    m = np.asarray(m)[:3, :3]
    k = np.array([[m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
                  [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
                  [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
                  [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], np.trace(m)]]) / 3
    _, v = np.linalg.eigh(k)
    x, y, z, w = v[:, -1]
    return tuple(float(c) for c in ((w, x, y, z) if w >= 0 else (-w, -x, -y, -z)))


# Camera link (x forward, z up) -> optical frame (x right, y down, z forward): quaternion -0.5 0.5 -0.5 0.5
OPTICAL = quat_to_matrix(-0.5, 0.5, -0.5, 0.5)


def urdf_joints(path=None) -> dict:
    """{joint: (parent, child, 4x4)} of the robot's URDF, the only source of the sensor poses."""
    path = path or robot_repos() / 'transformations' / 'src' / 'roberta' / 'urdf' / 'roberta.urdf'
    joints = {}
    for j in ET.parse(path).getroot().findall('joint'):
        o = j.find('origin')
        joints[j.get('name')] = (
            j.find('parent').get('link'), j.find('child').get('link'),
            pose([float(v) for v in o.get('xyz', '0 0 0').split()],
                 rpy_matrix(*[float(v) for v in o.get('rpy', '0 0 0').split()])))
    return joints


def sensor_poses(cfg: dict, urdf=None) -> dict:
    """True sensor poses in base_link. The camera gets the true tilt, which the URDF does not know."""
    j = urdf_joints(urdf)
    cam = cfg['camera']
    link = j['base_to_camera0'][2].copy()
    link[:3, :3] = rpy_matrix(0, -math.radians(cam['tilt_deg']), 0)
    link[2, 3] += cam['z_error']
    color = link @ pose(cam['color_translation'], quat_to_matrix(*cam['color_quaternion_xyzw']))
    optical = pose([0, 0, 0], OPTICAL)
    return {
        'laser': j['base_to_laser'][2],
        'tof_frame': j['base_to_tof'][2] @ j['tof_to_tof_frame'][2],
        'camera_link': link,
        'infra1': link @ optical,
        'infra2': link @ pose([0, -cam['baseline'], 0], np.eye(3)) @ optical,
        'color': color @ optical,
        'imu': link @ pose(cam['imu_translation'], np.eye(3)) @ optical,
    }


def color_profile(cfg: dict, wanted: str) -> str:
    """Name in color_profiles of a COLOR_PROFILE of the navigation, e.g. 1280x720x15; the rate stays 15 Hz."""
    name = 'x'.join(wanted.strip().split('x')[:2])
    if name not in cfg['camera']['color_profiles']:
        raise ValueError(f'Color profile {wanted!r}, there are {", ".join(cfg["camera"]["color_profiles"])}')
    return name


def intrinsics(cfg: dict, name: str, profile: str = '') -> dict:
    """Intrinsics of 'infra' (also depth) or 'color', as rendered and as published."""
    cam = cfg['camera']
    k = dict(cam['infra'] if name == 'infra' else cam['color_profiles'][profile or cam['color_profile']])
    if cam['principal_point'] == 'centered':
        k['cx'], k['cy'] = k['width'] / 2, k['height'] / 2
    return k


def tof_rays(cfg: dict) -> np.ndarray:
    """Unit ray directions in tof_frame [n, n, 3], n = zones * rays_per_zone.

    Row = angle a, column = angle b, both from - to +. x of tof_frame points down, so the first row looks
    down most. The order of the zones is the driver's: a point is (-d sin a, d sin b, d).
    """
    t = cfg['tof']
    n = t['zones'] * t['rays_per_zone']
    angle = np.radians(((np.arange(n) + 0.5) / n - 0.5) * t['fov_deg'])
    a, b = np.meshgrid(angle, angle, indexing='ij')
    d = np.stack([-np.tan(a), np.tan(b), np.ones_like(a)], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)
