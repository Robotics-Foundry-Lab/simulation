"""The simulated worlds as lists of boxes and upright cylinders (section 7 of the plan). No Isaac Sim.

stage.py turns them into USD, geometry.py casts rays at them. Boxes and cylinders are exact colliders,
so raycasts (ToF) see the same shapes as the renderer (cameras, lidar).
"""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import zlib

import numpy as np


@dataclass
class Prim:
    name: str
    kind: str                       # box | cylinder (size = diameter, diameter, height)
    center: tuple
    size: tuple
    yaw: float = 0.0
    pitch: float = 0.0
    color: tuple = (0.75, 0.73, 0.70)
    texture: str = ''               # '' | noise | wood | carpet, see textures.py
    ramp: bool = False              # drivable, does not count as an obstacle

    def _half_height(self):
        return (abs(self.size[0] * math.sin(self.pitch)) + abs(self.size[2] * math.cos(self.pitch))) / 2

    def bottom(self):
        return self.center[2] - self._half_height()

    def top(self):
        return self.center[2] + self._half_height()


@dataclass
class World:
    name: str
    description: str
    prims: list
    start: tuple = (0.0, 0.0, 0.0)              # x, y, yaw
    goals: list = field(default_factory=list)   # (x, y, yaw) in the world frame
    floor: str = 'default'                      # floors in physics.yaml
    floor_texture: str = 'wood'
    size: tuple = (12.0, 12.0)
    timeout: float = 60.0                       # s of simulated time per goal
    min_clearance: float = 0.0                  # a run fails below this
    max_ekf_jump: float = 0.0                   # m between two EKF messages, 0 = not checked
    max_map_error: float = 0.0                  # m, 95 % of the occupied map cells; 0 = not checked
    usd: str = ''                               # one of NVIDIA's environments (tools/get_environment.py)
    exposure: float = 1.0                       # of the cameras; darker rooms need more, like with auto exposure


def box(name, x, y, z0, sx, sy, sz, **kw):
    return Prim(name, 'box', (x, y, z0 + sz / 2), (sx, sy, sz), **kw)


def cylinder(name, x, y, z0, d, h, **kw):
    return Prim(name, 'cylinder', (x, y, z0 + h / 2), (d, d, h), **kw)


def room(x0, x1, y0, y1, height=2.4, t=0.1, texture='noise', blank=()):
    """Four walls whose inner faces are at the given coordinates."""
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    walls = [('wall_front', x1 + t / 2, cy, t, ly + 2 * t), ('wall_back', x0 - t / 2, cy, t, ly + 2 * t),
             ('wall_left', cx, y1 + t / 2, lx, t), ('wall_right', cx, y0 - t / 2, lx, t)]
    return [box(n, x, y, 0, sx, sy, height, texture='' if n in blank else texture)
            for n, x, y, sx, sy in walls]


def shoe(name, x, y, yaw, height=0.08):
    """29 cm long; 4.5 cm high at the toe, `height` at the heel, like the one of run 0012."""
    def part(n, along, length, width, h):
        return box(f'{name}_{n}', x + along * math.cos(yaw), y + along * math.sin(yaw), 0, length, width, h,
                   yaw=yaw, color=(0.12, 0.12, 0.14))
    return [part('toe', 0.075, 0.14, 0.095, 0.045), part('middle', -0.02, 0.06, 0.085, min(0.06, height)),
            part('heel', -0.095, 0.10, 0.075, height)]


def office_chair(name, x, y, yaw=0.0):
    """Star base with five arms, 3-7 cm high, column and seat."""
    prims = [cylinder(f'{name}_hub', x, y, 0.045, 0.07, 0.06, color=(0.1, 0.1, 0.1)),
             cylinder(f'{name}_column', x, y, 0.10, 0.05, 0.34, color=(0.3, 0.3, 0.3)),
             box(f'{name}_seat', x, y, 0.44, 0.48, 0.48, 0.08, yaw=yaw, color=(0.2, 0.25, 0.35)),
             box(f'{name}_back', x - 0.24 * math.cos(yaw), y - 0.24 * math.sin(yaw), 0.55, 0.06, 0.44, 0.5,
                 yaw=yaw, color=(0.2, 0.25, 0.35))]
    for i in range(5):
        a = yaw + i * 2 * math.pi / 5
        prims.append(box(f'{name}_arm{i}', x + 0.16 * math.cos(a), y + 0.16 * math.sin(a), 0.045,
                         0.28, 0.035, 0.025, yaw=a, color=(0.1, 0.1, 0.1)))
        prims.append(cylinder(f'{name}_caster{i}', x + 0.29 * math.cos(a), y + 0.29 * math.sin(a), 0.0,
                              0.045, 0.05, color=(0.05, 0.05, 0.05)))
    return prims


def table(name, x, y, sx, sy, height=0.74, leg=0.05):
    prims = [box(f'{name}_top', x, y, height - 0.03, sx, sy, 0.03, texture='wood')]
    for i, (a, b) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        prims.append(box(f'{name}_leg{i}', x + a * (sx - leg) / 2, y + b * (sy - leg) / 2, 0,
                         leg, leg, height - 0.03, texture='wood'))
    return prims


def calib(**_):
    """Room with walls at known distances, one box, one blank wall, a ramp."""
    return World(
        'calib', 'Flat floor, walls at x = +3 / -2 and y = +/-2.5 m, one box in front to the left, a ramp',
        room(-2.0, 3.0, -2.5, 2.5, blank=('wall_back',)) + [
            box('box', 1.5, 1.0, 0, 0.4, 0.3, 0.5, color=(0.7, 0.25, 0.15), texture='noise'),
            Prim('ramp', 'box', (-0.8, -1.7, 0.01), (0.9, 0.7, 0.02), pitch=math.radians(5), ramp=True,
                 texture='wood')],
        goals=[(1.8, 0.0, 0.0), (2.2, -1.5, -1.57), (0.5, -1.2, 3.14), (-1.2, 0.0, 1.57), (-1.0, 1.7, 0.0),
               (0.6, 1.8, 0.0), (2.3, 1.8, -1.57), (2.2, 0.2, 3.14), (0.8, -0.6, 3.14), (0.0, 0.0, 0.0)],
        max_map_error=0.05)


def loop(**_):
    """20 m around furniture and back to the start, for the drift of cuVSLAM and the EKF."""
    return World('loop', 'Loop of 20 m through a room with texture on all walls',
                 room(-1.0, 7.0, -1.0, 5.0) + table('table', 3.6, 2.0, 1.4, 0.8)
                 + office_chair('chair', 2.0, 2.2, 0.4)
                 + [box('cupboard', 5.0, 2.2, 0, 0.4, 0.8, 1.2, texture='noise')],
                 goals=[(3.0, 0.0, 0.0), (6.0, 0.0, 1.57), (6.0, 4.0, 3.14), (3.0, 4.0, 3.14), (0.0, 4.0, -1.57),
                        (0.0, 0.0, 0.0)], max_map_error=0.08)


def home(**_):
    """A template for your own world: walls, a doorway and furniture; x forward, y left, all in m."""
    return World('home', 'Two rooms with a doorway, for driving around',
                 room(-1.0, 7.0, -2.5, 2.5) + [
                     box('wall_a', 3.0, 1.55, 0, 0.1, 1.9, 2.4, texture='noise'),       # doorway of 1 m between them
                     box('wall_b', 3.0, -1.45, 0, 0.1, 2.1, 2.4, texture='noise'),
                     box('sofa', 1.0, 2.0, 0, 1.8, 0.8, 0.7, color=(0.25, 0.3, 0.45)),
                     box('shelf', 6.75, 0.0, 0, 0.35, 1.6, 1.8, texture='wood')]
                 + table('table', 5.0, 1.4, 1.2, 0.8) + office_chair('chair', 5.0, 0.3, 1.0)
                 + shoe('shoe', 1.6, -1.2, 0.8),
                 goals=[(2.0, 0.0, 0.0), (4.2, -0.5, 0.0), (6.0, -1.8, 1.57), (0.0, 0.0, 0.0)])


def empty(**_):
    """Only a floor; for the slip and speed calibration."""
    return World('empty', 'Only a floor', [], size=(60.0, 60.0))


def shoe_on_path(height=0.08, **_):
    return World('shoe', 'A shoe lies on the direct path (run 0012)',
                 room(-1.0, 4.0, -1.5, 1.5) + shoe('shoe', 1.5, 0.02, math.radians(70), height),
                 goals=[(3.0, 0.0, 0.0)])


def chair_base(**_):
    return World('chair', 'Office chair with a low star base on the direct path (Nov 1)',
                 room(-1.0, 4.0, -1.8, 1.8) + office_chair('chair', 1.6, 0.05, math.radians(200)),
                 goals=[(3.2, 0.0, 0.0)])


def narrow_passage(gap=0.45, **_):
    """gap [A]: width of the opening; the robot is 0.19-0.21 m wide."""
    side = 1.5 - gap / 2
    return World('narrow', f'Opening of {gap:.2f} m in a wall (runs 0010, 0011)',
                 room(-1.0, 4.0, -1.5, 1.5) + [
                     box('jamb_left', 1.5, gap / 2 + side / 2, 0, 0.15, side, 2.0, texture='noise'),
                     box('jamb_right', 1.5, -gap / 2 - side / 2, 0, 0.15, side, 2.0, texture='noise')],
                 goals=[(3.0, 0.0, 0.0)], min_clearance=0.02)


def low_object_beside(**_):
    """The circle of the turning robot has a radius of 0.173 m: 2.7 cm are left."""
    return World('beside', 'Low object close beside the robot, which has to turn around (run 0009)',
                 room(-1.5, 2.5, -1.5, 1.5) + [
                     box('low_object', 0.0, 0.25, 0, 0.20, 0.10, 0.06, color=(0.5, 0.35, 0.1))],
                 goals=[(-0.9, 0.0, 3.14)])


def corners(**_):
    """Around a pallet and a chair, both ways. In a tight turn they are at the robot's front corner: too close for the
    camera, beside the view of the ToF sensor and below the lidar."""
    tour = [(2.0, 0.75), (3.1, 0.0), (2.0, -0.75), (0.9, 0.0), (2.0, 0.75), (3.6, 0.5), (4.6, 0.65), (5.3, 0.0),
            (4.6, -0.65), (3.9, 0.0), (4.6, 0.65), (3.3, 0.3)]
    return World('corners', 'Tight turns around a pallet and a chair, both lower than the lidar',
                 room(-1.0, 6.5, -2.0, 2.0) + [
                     box('pallet', 2.0, 0.0, 0, 1.2, 0.8, 0.14, color=(0.6, 0.45, 0.25), texture='wood')]
                 + office_chair('chair', 4.6, 0.0, 0.4),
                 goals=route((0.0, 0.0, 0.0), tour + tour[::-1] + [(0.0, 0.0)]))


def blank_wall(**_):
    return World('blank_wall', 'Fast turns in front of a blank wall (cuVSLAM spikes)',
                 room(-2.5, 0.7, -2.0, 2.0, blank=('wall_front',)),
                 goals=[(0.0, 0.0, 3.14), (0.0, 0.0, 0.0), (0.0, 0.0, 3.14)], max_ekf_jump=0.10)


def read_map(yaml_path):
    """(occupied [rows, cols] with row 0 = smallest y, resolution, origin) of a stored slam_toolbox map."""
    path = Path(yaml_path)
    values = dict(line.split(':', 1) for line in path.read_text().splitlines() if ':' in line)
    data = (path.parent / values['image'].strip()).read_bytes()
    pos, idat, head = 8, b'', None
    while pos < len(data):
        n, kind = int.from_bytes(data[pos:pos + 4], 'big'), data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + n]
        head = body if kind == b'IHDR' else head
        idat += body if kind == b'IDAT' else b''
        pos += 12 + n
    w, h = int.from_bytes(head[:4], 'big'), int.from_bytes(head[4:8], 'big')
    raw = np.frombuffer(zlib.decompress(idat), np.uint8)
    if head[8:10] != b'\x08\x00' or raw.size != h * (w + 1) or raw[::w + 1].any():
        raise ValueError(f'{path}: expected an 8 bit grey PNG as written by the feature manager')
    image = raw.reshape(h, w + 1)[::-1, 1:]
    origin = [float(v) for v in values['origin'].strip(' []').split(',')[:2]]
    limit = float(values.get('occupied_thresh', 0.65))
    return (255 - image.astype(float)) / 255 > limit, float(values['resolution']), origin


def map_walls(occupied, resolution, origin, height=2.4):
    """Merge the occupied cells into as few boxes as a greedy search finds."""
    left, prims = occupied.copy(), []
    rows, cols = left.shape
    for r in range(rows):
        for c in range(cols):
            if not left[r, c]:
                continue
            right = c
            while right < cols and left[r, right]:
                right += 1
            down = r + 1
            while down < rows and left[down, c]:
                down += 1
            if right - c >= down - r:
                r1, c1 = r + 1, right
                while r1 < rows and left[r1, c:c1].all():
                    r1 += 1
            else:
                r1, c1 = down, c + 1
                while c1 < cols and left[r:r1, c1].all():
                    c1 += 1
            left[r:r1, c:c1] = False
            sx, sy = (c1 - c) * resolution, (r1 - r) * resolution
            prims.append(box(f'wall_{len(prims)}', origin[0] + c * resolution + sx / 2,
                             origin[1] + r * resolution + sy / 2, 0, sx, sy, height, texture='noise'))
    return prims


def flat(map_yaml=None, scene_json=None, **_):
    """The real home: walls from a stored map, furniture from the boxes of a 3D scan. Both optional."""
    if not map_yaml and not scene_json:
        raise ValueError('World "flat" needs --map <navigation/maps/NAME.yaml> and/or '
                         '--scene <env_reconstruction/models/NAME/scene.json>')
    prims = map_walls(*read_map(map_yaml)) if map_yaml else []
    if scene_json:
        scene = json.loads(Path(scene_json).read_text())
        floor = scene['floor']['z']
        if not map_yaml:
            for i, w in enumerate(scene['walls']):
                a, b = np.array(w['from'][:2]), np.array(w['to'][:2])
                length = float(np.linalg.norm(b - a))
                prims.append(box(f'wall_{i}', *((a + b) / 2), 0, length, 0.06, 2.4, texture='noise',
                                 yaw=math.atan2(*(b - a)[::-1])))
        for o in scene['objects']:
            (x, y, z), (sx, sy, sz) = o['center'], o['size']
            name = f'object_{o["segment"]}'
            if o['label'] in ('door', 'window', 'curtain', 'mirror', 'picture', 'rug', 'whiteboard'):
                continue            # part of a wall or flat on the floor
            if o['label'] in ('table', 'desk') and abs(o['yaw']) < 0.02:
                prims += table(name, x, y, sx, sy, z + sz / 2 - floor)
            elif o['label'] == 'office chair':
                prims += office_chair(name, x, y, o['yaw'])
            else:
                prims.append(box(name, x, y, z - sz / 2 - floor, sx, sy, sz, yaw=o['yaw'], texture='noise'))
    pts = np.array([p.center[:2] for p in prims])
    size = tuple(float(v) for v in 2 * np.abs(pts).max(0) + 4)
    return World('flat', 'The real home', prims, size=size)


def office(**_):
    """31 x 88 m, 1400 m2 of it can be reached. No prims: clearance and errors of the map are not known."""
    start = (-13.0, 33.0, math.radians(90))
    # 111 m through the northern half, e.g. to record it: around the desks, the north side, the rooms in the east
    # and back into the open-plan area
    tour = [(-18, 32.5), (-22, 35.5), (-22, 41), (-22, 47), (-17, 49), (-17, 52.5), (-13, 52.3), (-8, 52.2), (-3, 52),
            (-1, 54), (-3, 50), (-3, 46), (-3, 42), (-3, 38), (-3, 34), (-2, 30.5), (-3.8, 28.4), (-6, 28.4), (-7, 30),
            (-10, 31.5), (-13, 33), (-13, 40), (-13.5, 46), (-13, 38), (-13, 33)]
    return World('office', "NVIDIA's office: open-plan area, corridors, meeting rooms, reception", [],
                 start=start, goals=route(start, tour), usd='Office/office.usd', exposure=10.0)


def hospital(**_):
    """72 x 41 m, 900 m2 of it can be reached: corridors, waiting area, a few open patient rooms."""
    start = (-4.0, 10.5, 0.0)
    return World('hospital', "NVIDIA's hospital: long corridors, waiting area, patient rooms", [], start=start,
                 goals=route(start, [(5, 9), (8, 5), (6, -1), (0, -1.5), (-8.5, 2), (-20, 3.5), (-23, 9), (-22, 12), (-4, 10.5)]),
                 usd='Hospital/hospital.usd')


def warehouse(**_):
    """32 x 54 m, one hall. The shelves stand between y = 9 and 25 m, the rest is empty."""
    # Between two shelves: further south, the lidar sees nothing behind the robot, which then stands outside of the map
    start = (-12.5, 12.0, math.radians(90))
    return World('warehouse', "NVIDIA's warehouse: a big hall with seven rows of shelves", [], start=start,
                 goals=route(start, [(-12.5, 27.5), (-7.5, 27.5), (-7.5, 7), (-2.8, 7), (-2.8, 3), (-12.5, 3), (-12.5, 12)]),
                 usd='Simple_Warehouse/full_warehouse.usd')


def route(start, points):
    """Goals at the points, each looking towards the next one."""
    ahead = points[1:] + [start[:2]]
    return [(float(x), float(y), start[2] if (u, v) == (x, y) else math.atan2(v - y, u - x))
            for (x, y), (u, v) in zip(points, ahead)]


WORLDS = {'office': office, 'hospital': hospital, 'warehouse': warehouse,
          'calib': calib, 'loop': loop, 'home': home, 'empty': empty,
          'shoe': shoe_on_path, 'chair': chair_base, 'narrow': narrow_passage,
          'beside': low_object_beside, 'corners': corners, 'blank_wall': blank_wall, 'flat': flat}
OBSTACLE_SCENES = ('shoe', 'chair', 'narrow', 'beside', 'corners', 'blank_wall')


def make_world(name, **options) -> World:
    if name not in WORLDS:
        raise ValueError(f'Unknown world {name!r}, there are {", ".join(WORLDS)}')
    return WORLDS[name](**options)
