"""Physics only: slip in place and speed error for a list of settings, all in one start of Isaac Sim.

    ./python.sh tools/calibrate_drive.py [--rates 0.5,1,2] [KEY=VALUE[,KEY=VALUE...] ...]

Each argument is one variant, e.g. floors.default.lateral_grip=1.2. Without arguments: both floors as
they are in config/physics.yaml.
"""

import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'sim'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('variants', nargs='*')
    p.add_argument('--rates', type=lambda s: [float(v) for v in s.split(',')], default=[0.5, 1.0, 2.0], help='commanded rad/s')
    p.add_argument('--trace', action='store_true', help='print poses while running')
    p.add_argument('--json')
    args = p.parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'disable_viewport_updates': True})
    try:
        results = run(app, args)
    except BaseException:
        import traceback
        traceback.print_exc()
        app.close()
        raise
    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=1))
    app.close()


def run(app, args):
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.simulation_manager import SimulationManager
    import numpy as np
    import omni.usd
    import robot
    from run_sim import overrides
    import simconfig
    import stage as stage_builder
    import worlds

    results = {}
    for variant in args.variants or ['floor=default', 'floor=carpet']:
        items = dict(item.split('=', 1) for item in variant.split(','))
        floor = items.pop('floor', 'default')
        cfg = simconfig.load_config('base', overrides([f'{k}={v}' for k, v in items.items()]))
        world = worlds.make_world('empty')
        world.floor = floor
        hz = cfg['rates']['physics']
        omni.usd.get_context().new_stage()
        app.update()
        stage = omni.usd.get_context().get_stage()
        stage_builder.build_world(stage, world, cfg, ROOT / 'assets' / 'generated' / 'textures')
        robot.build_robot(stage, cfg, world)
        SimulationManager.setup_simulation(dt=1.0 / hz, device='cpu')
        app_utils.play()
        app.update()
        car = robot.Drive(cfg, world)
        r = cfg['robot']
        arm = r['half_wheelbase'] + r['half_track']

        def drive(v, w, seconds, measure=0.0):
            """Mean (true v, true w, wheel v, wheel w) of the last `measure` seconds."""
            left, right = (v - w * arm) / r['wheel_radius'], (v + w * arm) / r['wheel_radius']
            car.set_targets({n: left if robot.WHEELS[n][1] > 0 else right for n in car.names})
            rows = []
            for i in range(int(seconds * hz)):
                SimulationManager.step()
                car.read()
                if args.trace and i % 30 == 0:
                    print(f'  {i / hz:.2f} s position', np.round(car.position, 4), 'loads', np.round(car.loads, 1),
                          'speeds', np.round(car.speeds, 2), 'turn', round(float(car.angular[2]), 3), flush=True)
                if i >= (seconds - measure) * hz:
                    left, right = (car.speeds[k].mean() * r['wheel_radius'] for k in (slice(0, 2), slice(2, 4)))
                    rows.append((car.linear[0], car.angular[2], (left + right) / 2, (right - left) / 2 / arm))
            return np.mean(rows, 0) if rows else None

        drive(0, 0, 1.0)
        row = {'height': round(float(car.position[2]), 5), 'load N': round(float(car.loads.sum()), 1)}
        for w in args.rates:
            _, true, _, wheel = drive(0, w, 2.5, 1.0)
            row[f'slip at {w} rad/s'] = round(float(true / wheel), 3)
            drive(0, 0, 0.5)
        true, _, wheel, _ = drive(0.5, 0, 2.0, 1.0)
        row['speed error'] = round(float(true / wheel - 1), 4)
        for v, w in ((0.1, 1.0), (0.2, 1.0), (0.4, 1.0), (0.4, 2.0)):
            true, turn, wheel, wheel_turn = drive(v, w, 2.5, 1.0)
            row[f'slip at {v} m/s, {w} rad/s'] = round(float(turn / wheel_turn), 3)
        results[variant] = row
        print('RESULT', variant, json.dumps(row), flush=True)
        app_utils.stop()
        app.update()
    return results


if __name__ == '__main__':
    main()
