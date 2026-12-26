import io
import json
import math

from geometry import clearance, raycast
import numpy as np
import pytest
import relay_io
import simconfig
import tyres
import worlds


@pytest.fixture(scope='module')
def cfg():
    return simconfig.load_config('full')


def test_every_profile_loads():
    for name in ('base', 'depth', 'full', 'split', 'hil'):
        assert 'lidar' in simconfig.load_config(name)['sensors']


def test_rates_divide_evenly(cfg):
    r = cfg['rates']
    assert r['physics'] % r['render'] == 0
    for name in ('infra', 'depth', 'color', 'lidar'):
        assert r['render'] % r[name] == 0
    for name in ('gyro', 'accel'):
        assert r['physics'] % r[name] == 0


def test_quaternions():
    rng = np.random.default_rng(1)
    for rpy in rng.uniform(-3, 3, (20, 3)):
        m = simconfig.rpy_matrix(*rpy)
        w, x, y, z = simconfig.matrix_to_quat(m)
        assert np.allclose(simconfig.quat_to_matrix(x, y, z, w), m)


def test_accelerometer_direction(cfg):
    """Section 4.4: about (0, -9.5, +2.5) at 15 deg tilt."""
    tilted = simconfig.merge(cfg, {'camera': {'tilt_deg': 15.0}})
    up = simconfig.sensor_poses(tilted)['imu'][:3, :3].T @ [0, 0, 9.81]
    assert np.allclose(up, [0, -9.48, 2.54], atol=0.01)


def test_tof_frame(cfg):
    """z along the line of sight (10 deg down), x down, y left."""
    r = simconfig.sensor_poses(cfg)['tof_frame'][:3, :3]
    assert np.allclose(r[:, 2], [math.cos(math.radians(10)), 0, -math.sin(math.radians(10))], atol=1e-4)
    assert r[2, 0] < -0.98 and r[1, 1] > 0.99
    rays = simconfig.tof_rays(cfg)
    assert rays.shape == (40, 40, 3)
    assert (r @ rays[0, 20])[2] < (r @ rays[-1, 20])[2]         # the first row looks down


def test_stereo_baseline(cfg):
    p = simconfig.sensor_poses(cfg)
    assert np.allclose(p['infra1'][:3, :3], p['infra2'][:3, :3])
    assert np.allclose(np.linalg.inv(p['infra1']) @ p['infra2'][:, 3], [0.0502, 0, 0, 1], atol=1e-9)


def test_raycast_known_distances():
    w = worlds.calib()
    d = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, -1], [0, 0, 1.0]])
    assert np.allclose(raycast([0, 0, 0.6], d, w.prims), [3, 2, 2.5, 2.5, 0.6, np.inf])


def test_raycast_shapes():
    prims = [worlds.cylinder('c', 2, 0, 0, 0.5, 1), worlds.box('b', 0, 3, 0, 1, 1, 1, yaw=math.pi / 4)]
    d = np.array([[1, 0, 0], [0, 1, 0], [0, -1, 0.0]])
    assert np.allclose(raycast([0, 0, 0.5], d, prims), [1.75, 3 - math.sqrt(0.5), np.inf])
    assert raycast([2, 0, 5], np.array([0, 0, -1.0]), prims) == pytest.approx(4)
    assert raycast([2, 0, 0.5], np.array([1.0, 0, 0]), prims) == pytest.approx(0.25)     # from inside


def test_clearance():
    wall = [worlds.box('wall', 1, 0, 0, 0.1, 4, 2)]
    assert clearance(0, 0, 0, wall)[0] == pytest.approx(0.95 - 0.145)
    assert clearance(0, 0, math.pi / 2, wall)[0] == pytest.approx(0.95 - 0.095)
    assert clearance(0.85, 0, 0, wall)[0] < 0
    post = [worlds.cylinder('post', 0, 0.3, 0, 0.1, 1)]
    assert clearance(0, 0, 0, post)[0] == pytest.approx(0.3 - 0.05 - 0.095)
    over = [worlds.box('table', 0, 0, 0.7, 1, 1, 0.03)]
    assert clearance(0, 0, 0, over)[0] == math.inf
    bar = [worlds.box('bar', 0, 0, 0, 2, 0.02, 0.1)]            # crosses the robot, no corner inside
    assert clearance(0, 0, 0, bar)[0] < 0


@pytest.mark.parametrize('name', [n for n in worlds.WORLDS if n != 'flat'])
def test_worlds_start_free(name):
    w = worlds.make_world(name)
    assert clearance(*w.start, w.prims)[0] > 0.02
    for goal in w.goals:
        assert clearance(*goal, w.prims)[0] > 0.1, goal
    assert len({p.name for p in w.prims}) == len(w.prims)
    assert all(p.bottom() > -0.05 for p in w.prims)


@pytest.mark.parametrize('name', ['shoe', 'chair'])
def test_obstacle_is_on_the_direct_path(name):
    w = worlds.make_world(name)
    gx = w.goals[0][0]
    assert min(clearance(x, 0, 0, w.prims)[0] for x in np.linspace(0, gx, 100)) < 0


def test_low_objects_are_invisible_to_the_lidar(cfg):
    """That is what makes these scenes hard."""
    z = simconfig.sensor_poses(cfg)['laser'][2, 3]
    assert max(p.top() for p in worlds.shoe('s', 0, 0, 0)) < z
    assert max(p.top() for p in worlds.low_object_beside().prims if p.name == 'low_object') < z


def write_png(path, image):
    import struct
    import zlib

    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body))
    h, w = image.shape
    raw = b''.join(b'\0' + row.tobytes() for row in image)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b''))


def test_flat_from_map_and_scan(tmp_path):
    grid = np.zeros((40, 60), bool)             # row 0 = smallest y
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = True
    grid[10:14, 20:30] = True
    write_png(tmp_path / 'home.png', np.where(grid, 0, 254).astype(np.uint8)[::-1])
    (tmp_path / 'home.yaml').write_text('image: home.png\nmode: trinary\nresolution: 0.05\n'
                                        'origin: [-1.0, -0.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n')
    (tmp_path / 'scene.json').write_text(json.dumps({'floor': {'z': 0.1}, 'walls': [], 'objects': [
        {'segment': 10, 'label': 'sofa', 'center': [1.4, 1.0, 0.5], 'size': [0.4, 0.3, 0.8], 'yaw': 0.0},
        {'segment': 11, 'label': 'rug', 'center': [0.4, 0.4, 0.1], 'size': [0.4, 0.3, 0.01], 'yaw': 0.0}]}))
    w = worlds.make_world('flat', map_yaml=tmp_path / 'home.yaml', scene_json=tmp_path / 'scene.json')
    area = sum(p.size[0] * p.size[1] for p in w.prims if p.name.startswith('wall'))
    assert area == pytest.approx(grid.sum() * 0.05 ** 2)
    block = [p for p in w.prims if abs(p.center[0] - 0.25) < 1e-6 and abs(p.center[1] - 0.1) < 1e-6]
    assert len(block) == 1 and block[0].size[:2] == pytest.approx((0.5, 0.2))
    assert [p.name for p in w.prims if p.name.startswith('object')] == ['object_10']
    assert w.prims[-1].bottom() == pytest.approx(0.0)


def test_tyres_turn_like_the_formula():
    cfg = simconfig.load_config('base')
    for floor, low, high in (('default', 0.75, 0.82), ('carpet', 0.65, 0.69)):
        expected = tyres.slip_ratio(cfg, floor)
        assert low < expected < high
        for v, w in ((0.0, 0.5), (0.0, -2.0), (0.4, 1.0)):
            assert tyres.steady_slip(cfg, floor, v, w, 0.5)[0] == pytest.approx(expected, abs=0.005)


def test_tyres_roll_straight_and_hold_on_a_slope():
    cfg = simconfig.load_config('base')
    assert tyres.steady_slip(cfg, 'default', 0.5, 1e-9, 0.5)[1] == pytest.approx(0.5, abs=1e-4)
    t = tyres.for_robot(cfg, 'default', 1 / 180)
    loads = t.even_loads(41.2)
    assert loads.sum() == pytest.approx(41.2) and loads.std() < 0.01
    v = np.zeros(3)
    for _ in range(180):
        f = t.forces(v, np.zeros(4), loads, gravity=(0.85, 0.0))        # 5 degrees
        v[:2] += (f.sum(0) / 4.2 + (0.85, 0.0)) / 180
    assert abs(v[0]) < 0.001


def test_tyre_force_stays_within_friction():
    cfg = simconfig.load_config('base')
    t = tyres.for_robot(cfg, 'default', 1 / 180)
    f = t.forces((0.0, 0.0, 0.0), np.full(4, 2.0), np.full(4, 10.0))
    assert np.allclose(f[:, 0], 8.0, atol=0.01) and np.allclose(f[:, 1], 0.0, atol=1e-6)


def test_relay_messages_survive_the_pipe():
    image = np.arange(24, dtype=np.float32).reshape(4, 6)
    calls = [('clock', (1.5,)), ('joint_states', (2.0, {'front_left': 1.0}, None)),
             ('image', (2.0, 'depth', '32FC1', image))]
    stream = io.BytesIO(b''.join(b''.join(relay_io.pack(*c)) for c in calls))
    back = [relay_io.unpack(stream) for _ in calls]
    assert back[0] == ('clock', [1.5]) and back[1] == ('joint_states', [2.0, {'front_left': 1.0}, None])
    assert back[2][1][:3] == [2.0, 'depth', '32FC1'] and np.array_equal(back[2][1][3], image)
    with pytest.raises(EOFError):
        relay_io.unpack(stream)

def test_color_profile_of_the_navigation():
    cfg = simconfig.load_config('full')
    assert simconfig.color_profile(cfg, '1280x720x15') == '1280x720'
    assert simconfig.intrinsics(cfg, 'color', '1280x720')['width'] == 1280
    with pytest.raises(ValueError):
        simconfig.color_profile(cfg, '1920x1080x30')
