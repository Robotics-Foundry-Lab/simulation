"""Start Isaac Sim with a world, the robot and the sensors of a profile.

    ./python.sh sim/run_sim.py --world calib --profile base            (Isaac Sim's python)

ROS must NOT be sourced in the terminal: Isaac Sim then uses its bundled Humble libraries.
Physics runs at 180 Hz, rendering at 60 Hz (section 5 of the plan). All stamps are simulated time.
"""

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def arguments():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--world', default='calib')
    p.add_argument('--map', help='for --world flat: navigation/maps/NAME.yaml')
    p.add_argument('--scene', help='for --world flat: scene.json of a 3D scan')
    p.add_argument('--gap', type=float, help='for --world narrow: width of the opening in m')
    p.add_argument('--profile', default='base')
    p.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                   help='change a value of the config, e.g. --set camera.tilt_deg=15')
    p.add_argument('--gui', action='store_true', help='show the window')
    p.add_argument('--speed', type=float, default=1.0,
                   help='upper limit of simulated / real time; 0 = as fast as possible')
    p.add_argument('--duration', type=float, default=0.0, help='s of simulated time, 0 = endless')
    p.add_argument('--record', help='no ROS: write all raw sensor data to this .npz file')
    p.add_argument('--relay', nargs='?', const='127.0.0.1', metavar='HOST[:PORT]',
                   help='for Windows: publish through tools/relay.py in Docker instead of ROS here')
    p.add_argument('--drive', default='', help='with --record: "seconds,v,w seconds,v,w ..."')
    p.add_argument('--save-usd', help='also write the built stage to this file')
    return p.parse_args()


def overrides(items):
    import yaml
    out = {}
    for item in items:
        key, value = item.split('=', 1)
        node = out
        *parents, last = key.split('.')
        for part in parents:
            node = node.setdefault(part, {})
        node[last] = yaml.safe_load(value)
    return out


def main():
    args = arguments()
    if not (args.record or args.relay) and os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        sys.exit('Set ROS_DOMAIN_ID (42 for the simulation): on domain 0 the real robot would listen.')

    from isaacsim import SimulationApp
    import simconfig
    import worlds
    cfg = simconfig.load_config(args.profile, overrides(args.set))
    options = {k: v for k, v in (('map_yaml', args.map), ('scene_json', args.scene), ('gap', args.gap)) if v}
    world = worlds.make_world(args.world, **options)
    app = SimulationApp({'headless': not args.gui, 'width': 1280, 'height': 720, 'anti_aliasing': 3,
                         'enable_motion_bvh': 'lidar' in cfg['sensors'],
                         'disable_viewport_updates': not args.gui})
    try:
        run(app, args, cfg, world)
    except BaseException:
        import traceback
        traceback.print_exc()       # SimulationApp.close() ends the process before Python would print it
        app.close(exit_code=1) if 'exit_code' in app.close.__code__.co_varnames else app.close()
        raise
    app.close()


def run(app, args, cfg, world):
    import carb
    import omni.timeline
    import omni.usd
    import warp as wp
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
    import isaacsim.core.experimental.utils.app as app_utils

    sys.path.insert(0, str(HERE))
    import robot
    import stage as stage_builder

    rates, on = cfg['rates'], set(cfg['sensors'])
    physics, render = rates['physics'], rates['render']
    omni.usd.get_context().new_stage()
    app.update()
    stage = omni.usd.get_context().get_stage()
    generated = HERE.parent / 'assets' / 'generated'
    stage_builder.build_world(stage, world, cfg, generated / 'textures',
                              Path(os.environ.get('ISAAC_ASSETS') or generated / 'isaac'))
    poses = robot.build_robot(stage, cfg, world)
    if world.usd:
        # Otherwise the robot drives around before the cameras see materials; minutes at the very first start
        for _ in range(20):
            app.update()
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            app.update()
    if args.save_usd:
        Path(args.save_usd).parent.mkdir(parents=True, exist_ok=True)
        stage.Export(args.save_usd)
    if world.exposure != 1.0:
        settings = carb.settings.get_settings()
        settings.set('/rtx/post/tonemap/filmIso', settings.get('/rtx/post/tonemap/filmIso') * world.exposure)
    SimulationManager.setup_simulation(dt=1.0 / physics, device='cpu')

    if args.record:
        from recorder import Recorder
        program = [tuple(float(v) for v in part.split(',')) for part in args.drive.split()]
        io = Recorder(cfg, args.record, program)
    elif args.relay:
        from relay_io import RelayIO
        io = RelayIO(cfg, args.relay)
    else:
        app_utils.enable_extension('isaacsim.ros2.bridge')      # brings rclpy
        app.update()
        from ros_io import RosIO
        io = RosIO(cfg, 'isaac_sim')

    import camera
    import imu
    import lidar
    import tof
    imu_sensor = imu.Imu(poses) if 'imu' in on else None
    tof_sensor = tof.Tof(cfg, poses) if 'tof' in on else None
    lidar_sensor = lidar.RtxLidar(cfg) if 'lidar' in on else None
    cameras = camera.Cameras(cfg, poses) if on & {'infra', 'depth', 'color'} else None

    # Every app update = one render frame = exactly physics / render physics steps. Through the loop runner:
    # with /app/player/useFixedTimeStepping the timeline would wait 1/60 s of real time in every frame
    from omni.kit.loop import _loop
    loop = _loop.acquire_loop_interface()
    loop.set_manual_step_size(1.0 / render)
    loop.set_manual_mode(True)
    carb.settings.get_settings().set('/app/player/useFixedTimeStepping', False)
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_time_codes_per_second(render)
    timeline.set_target_framerate(render)
    timeline.set_end_time(1e9)
    timeline.commit()
    app_utils.play()
    app.update()
    drive = robot.Drive(cfg, world)
    if args.gui:
        from isaacsim.core.rendering_manager import ViewportManager
        view = '/OmniverseKit_Persp'
        ViewportManager.set_camera_view(view, eye=[-1.0, -0.6, 1.0], target=[0.4, 0.0, 0.1])

    step = [0]
    failure = []

    spent = {'physics callback': 0.0, 'update': 0.0, 'sensors': 0.0}

    def on_step(_dt, _context):
        begin = time.perf_counter()
        try:
            after_step(step[0])
        except Exception as exc:        # an exception in a Kit callback would only be logged
            failure.append(exc)
        step[0] += 1
        spent['physics callback'] += time.perf_counter() - begin

    def after_step(n):
        t = SimulationManager.get_simulation_time()
        io.clock(t)
        drive.read()
        io.joint_states(t, dict(zip(drive.names, drive.speeds)))
        if imu_sensor:
            reading = imu_sensor.read()
            if reading:
                io.imu(t, *reading)
        if tof_sensor and n % rates['tof_every_n_steps'] == 0:
            hits = tof_sensor.read()
            if hits is not None:
                io.image(t, 'tof_hits', '32FC1', hits)
        if n % (physics // 60) == 0:
            io.ground_truth(t, drive.position, drive.quat, drive.linear, drive.angular)

    callback = SimulationManager.register_callback(on_step, event=SimulationEvent.PHYSICS_POST_STEP)

    print(f'Simulating world {world.name}, sensors {", ".join(cfg["sensors"])}, '
          f'camera tilt {cfg["camera"]["tilt_deg"]} deg', flush=True)
    frame, begin, start = 0, SimulationManager.get_simulation_time(), time.monotonic()
    report = [start, begin]
    first_steps = step[0]
    while app.is_running() and not failure:
        now = SimulationManager.get_simulation_time()
        if args.duration and now - begin >= args.duration:
            break
        io.spin_once()
        command = io.wheel_command(now - begin if args.record else now)
        drive.set_targets(command)
        if cameras and not args.record and io.color_profile and io.color_profile != cameras.wanted:
            cameras.set_color_profile(io.color_profile)
        tick = time.perf_counter()
        if args.gui and frame % 2 == 0 and step[0] > first_steps:
            # Follow the robot, but keep the direction and distance that were chosen with the mouse
            ViewportManager.set_camera_view(view, target=[float(v) for v in drive.position], relative_tracking=True)
        app.update()
        spent['update'] += time.perf_counter() - tick
        tick = time.perf_counter()
        t = SimulationManager.get_simulation_time()
        if lidar_sensor:
            scan = lidar_sensor.read()
            if scan:
                io.scan(*scan)
        if cameras:
            wp.synchronize()        # otherwise every fifth frame or so is overwritten by the next one
            for stamp, name, encoding, pixels in cameras.read():
                io.image(stamp, name, encoding, pixels)
        spent['sensors'] += time.perf_counter() - tick
        frame += 1
        wall = time.monotonic()
        if wall - report[0] > 10:
            print(f't = {t:.1f} s, real-time factor {(t - report[1]) / (wall - report[0]):.2f}, '
                  f'{io.dropped} images dropped', flush=True)
            report = [wall, t]
        if args.speed:
            delay = start + (t - begin) / args.speed - wall
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.5:
                start = wall - (t - begin) / args.speed         # do not catch up after a slow phase
    wall, simulated = time.monotonic() - start, SimulationManager.get_simulation_time() - begin
    print(json.dumps({'simulated_s': round(simulated, 2), 'frames': frame,
                      'physics_steps': step[0] - first_steps,
                      # 'update' contains physics, its callback and rendering
                      'ms_per_frame': {k: round(1000 * v / max(frame, 1), 2) for k, v in spent.items()}}), flush=True)
    SimulationManager.deregister_callback(callback)
    io.close()
    if failure:
        raise failure[0]


if __name__ == '__main__':
    main()
