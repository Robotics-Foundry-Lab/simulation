# Measurements

All on 2026-12-26 with Isaac Sim 6.2.0 (pip), unless something else is stated.

## Phase 0: the PC

| | |
|---|---|
| System | Windows 11 Home, Ryzen 5 5600 (6 cores), 32 GB RAM |
| GPU | RTX 4070 Super, 12 GB, driver 621.47 |
| Isaac Sim | about 25 s to start, 73 s the first time; up to 10 GB of RAM while compiling shaders |
| Vulkan in Docker on Windows | only `llvmpipe` (CPU): Isaac Sim cannot run in a container here |

GPU memory of the simulator, on top of 1.2 GB for the Windows desktop, world `calib`:

| Profile | GPU memory | Computing time per frame of 1/60 s | Real-time factor |
|---|---|---|---|
| `base` | 1.6 GB | 17 ms | 0.95 without Nav2, 0.77 with Nav2 in Docker |
| `full` | 2.0 GB | 24-27 ms | 0.65 alone, 0.5 with everything in Docker |

About 8 GB are left for cuVSLAM and nvblox. With them, everything together takes about 4 GB in `home` and 6 GB in `office`.

A real-time factor of 0.5 is the lower limit for `camera_tilt` and the timeouts of `motor_control`. On Windows,
`full` is just there. Sending the images to Docker costs part of it, which is not needed on Ubuntu.

## Simulated sensors against exact geometry

`tools/check_isaac.py`, profile `full`, world `calib`, robot standing still:

| | Result | Limit |
|---|---|---|
| Lidar, error of the raw ranges | median below 0.01 mm | 10 mm |
| ToF, error of the raw rays | median below 0.01 mm | 3 mm |
| Depth, error of the raw pixels | median below 0.01 mm | 10 mm |
| Lidar sees the antenna | -21.5 to -15.0 deg | robot: -21.7 to -14.7 deg |
| Accelerometer at 20 deg tilt | (0.00, -9.22, 3.35) m/s² | expected (0.00, -9.22, 3.36) |
| Gyro / true yaw rate | 1.000 | |
| Rates | lidar 10, infrared 30, depth 30, color 15 Hz | |

`sim_adapter` adds noise, holes and missing rays afterwards, so these numbers show that poses, directions and
scales are right, not how realistic the noise is.

## Driving (phases 1 and 3)

Isaac Sim with the unmodified `motor_control` on the emulated motor bus, `tools/measure_drive.py`:

- 0.3 and 0.5 m/s, both directions: speed and wheel odometry agree within 0.1 %.
- Turning in place with 0.5, 1 and 2 rad/s: slip ratio 0.778 (floor `default`). More in [skid_steer.md](skid_steer.md).
- The robot stops when the commands stop.
- `motor_control` ran for 10 minutes on the emulated bus without a warning about missing replies (with the mock simulator,
  driving for about a minute of it).

## Navigation with profile `base` (phase 2)

Isaac Sim, the robot's own `transformations` and `motor_control`, and its SLAM, EKF and Nav2 configuration in the
container `navigation-lite`:

- `camera_tilt` found 19.99 deg, set were 20 deg.
- `check_contract.py`: all topics as specified.

| World | Result | Goals | Smallest distance | Map error (95 %) |
|---|---|---|---|---|
| `calib` | passed | 10 of 10 | 37.5 cm | 4.1 cm |
| `narrow` | passed | 1 of 1 | 12.9 cm | 4.3 cm |
| `chair` | passed | 1 of 1 | 5.6 cm | 4.3 cm |
| `blank_wall` | passed | 3 of 3 | 52.7 cm | 3.3 cm |
| `shoe` | **failed** | 0 of 1 | contact | 115.2 cm |
| `beside` | **failed** | 0 of 1 | contact | 174.4 cm |

`shoe` and `beside` fail because this configuration (`nav2_lidar.yaml`) only uses the lidar, 15 cm above the floor. The run
`shoe` looks like run 0012 on the robot: it drives onto the shoe, the wheels keep turning, and Nav2 reports success 1.7 m
before the goal.

## Low objects with the ToF layer

`--nav tof`: the robot's `nav2_nvblox.yaml` without `nvblox_layer` and `camera_layer`.

| World | Result | Smallest distance |
|---|---|---|
| `beside` | passed | 2.9 cm |
| `chair` | passed | 5.2 cm |
| `shoe`, run 1 | **failed**, stuck on the shoe | contact |
| `shoe`, run 2 | goal reached after 40 s, but **touched the shoe twice** | contact |

What happens at the shoe, from the recorded path of run 2:

1. The ToF sensor marks the shoe, and the robot stops just in front of it. This part works.
2. The global costmap has no ToF marking, so the planned path keeps leading straight through the shoe.
3. When the controller gives up, the behavior tree clears the local costmap (`ClearEntireCostmap` in
   `navigate_to_pose_aggressive.xml`), and with it the shoe. The robot creeps forward until it touches it.
4. In run 2, the 90 degree turn of the recovery brought it onto a free path.

On the robot, nvblox also puts obstacles into the global costmap. Whether it sees the shoe in time is not tested here. If it
does not, the same will happen. Ideas to try: mark the ToF hits in the global costmap too, and do not clear fresh ToF
hits.

## Noise after `sim_adapter`

Recorded in Isaac Sim, evaluated with `tools/compare_bags.py`. Robot values from sections 3 and 4 of the plan.

| | Simulation | Robot |
|---|---|---|
| Lidar at 1-2 m / 2-4 m | 3.4 / 14.5 mm | 3.4 / 15 mm |
| Accelerometer | 0.0124 m/s² | 0.013 m/s² |
| Slip ratio in curves | 0.77 | 0.76-0.80 (runs 0027, 0032) |
| Lidar rays without return | 1 % | about 10 % |
| ToF zones without return | 6 % | 20 % |

The last two depend on the room: `calib` has neither glass nor black furniture and no open doors.

## Topics of profile `full`

`check_contract.py --profile full` on Windows: 16 of 17 checks pass. `color/image_raw` arrives at 13-14 Hz instead of 15, because some
images get lost between the containers of Docker Desktop, whose network buffers cannot be enlarged. The simulator itself drops none.
With the mock simulator, all checks of `full` passed.

## Path planner: NavFn or Smac 2D

Exploration for five minutes (about 2 min of simulated time), one run each on 2026-12-27, `--nav isaac --profile full`,
`MAP_UPDATE_INTERVAL=1.0`. A recovery is one time backing up or turning on the spot.

| World | Planner | Recoveries | Failed plans | Driven | Smallest gap |
|---|---|---|---|---|---|
| `hospital` | NavFn | 14 | 35 | 31 m | 1 cm |
| | Smac 2D | 0 | 0 | 48 m | 35 cm |
| `warehouse` | NavFn | 22 | 56 | 23 m | contact |
| | Smac 2D | 2 | 0 | 37 m | contact |
| `home` | NavFn | 4 | 2 | 15 m | contact |
| | Smac 2D | 1 | 0 | 12 m | contact |
| `office`, 2026-12-26, other settings (1) | NavFn | 20 | 60 | 19 m | |
| | Smac 2D | 0 | 0 | 39 m | 2 cm |

(1) `cost_travel_multiplier` 2 instead of 8, map redrawn every 0.1 s.

- NavFn fails with "Failed to create a plan from potential when a legal potential was found": it knows that the goal can
  be reached but does not find the way back through its costs. It happens mostly with goals beside unexplored places. On
  the finished maps of the hospital, both planners found all of 80 routes. On a map of the office with many small gaps,
  NavFn found 101 of 144 and Smac 2D all.
- With both planners, the robot touched things that stick out below the lidar: pallets in the shelves and the base of the
  office chair. The planner did not know them, see the next section. In `home` with NavFn, it was a wall.
- A plan takes about 10 ms with both (median on the hospital maps), at most 0.03 s with NavFn and 0.1 s with Smac 2D.
  During the drives, the slowest took 0.3 to 0.4 s with both.
- `cost_travel_multiplier` 8: on 120 routes between the desks, the robot's center stays at least 0.36 m away from
  everything, with 2 only 0.16 m, with NavFn 0.30 m. The routes are 1 % longer.

The obstacle worlds with Smac 2D, all 10 runs passed. NavFn in brackets, from 2026-12-26:

| World | Runs | Smallest gap |
|---|---|---|
| `chair` | 3 of 3 (2 of 2) | 7.4-9.1 cm (4.0-5.7) |
| `shoe` | 2 of 2 (3 of 3) | 10.5-12.7 cm (8.3-9.4) |
| `narrow` | 2 of 2 (1 of 1) | 12.5-12.9 cm (13.0) |
| `beside` | 2 of 2 (1 of 2) | 2.9-3.4 cm (2.9) |
| `loop` | 1 of 1 (3 of 3) | 61 cm (50-55) |

## Obstacles below the lidar

Until 2026-12-27, only few of the camera's measurements reached Nav2: of about 29 point clouds of nvblox (3 MB each), 2 arrived.
What did arrive was forgotten as soon as the camera looked over it. Since then, `low_obstacle_layer` (in `navigation`) marks them
from a small depth image and remembers them. World `corners`: 25 goals around a pallet and an office chair, both ways.

| `corners`, near the robot | Before | Now |
|---|---|---|
| Outline of the chair base missing in the local costmap | 80 % | 21-26 % (1) |
| Outline of the pallet missing | 41 % | 32-36 % (1) |
| Chair base marked in the global costmap | 52 % | 98-99 % |

(1) Last measured one version earlier, which differs only in the global costmap. Marks count within 7 cm of the true outline. Many of the
missing ones were a little farther off, because the odometry drifts, or the camera had never seen that side.

Three runs of `corners` with the last two versions: no contact, smallest gap 0.5, 5.1 and 7.6 cm, 24 or 25 of 25 goals (one ended
35 cm off). With an earlier version, Nav2 cleared the costmap when it found no way, the marks were gone, and the robot drove into the
chair. Now they stay, unless Nav2 keeps clearing for 20 s.

Exploration of `warehouse` for five minutes, one run each:

| | Smallest gap | Recoveries | Longest standstill | Driven | Mapped |
|---|---|---|---|---|---|
| Before | contact with a pallet | 2 | 19 s | 38 m | 295 m² |
| Marks may reach into the robot | 1.0 cm | 74 | 24 s | 24 m | 105 m² |
| Now: the robot's outline is free in the global costmap | 0.8 cm | 0 | under 4 s | 42 m | 139 m² |

What remains:

- The exploration maps less of the warehouse than before. The lidar looks through the openings of the pallets, so it chooses goals
  behind the rows of pallets, and the robot drives along the rows looking for a way.
- Things less than about 6 cm above the floor, such as the casters of a chair, are not marked: the camera cannot tell them from the
  floor. The time-of-flight sensor sees them only straight ahead.
- Not tried on the real robot yet.

## SLAM comes too late in big worlds

With a `map_update_interval` of 0.1 s, the robot's setting until 2026-12-27, slam_toolbox redraws the whole map ten times
a second. Since then the default is 1 s, on the robot too. On the route of 111 m through the office:

| `map_update_interval` | slam_toolbox | Late positions (`Transform data too old`) | Recoveries | Route |
|---|---|---|---|---|
| 0.1 s | 107 % of a core | thousands, up to 2.4 s late | 97 | stuck after a third, walls twice in the map |
| 1.0 s | 50 % | 256 | 0 | complete, back at the start |

An image was being built during the first run, which took some of the computing time, but the load stayed the same
afterwards. The simulation runs at a third of real time, so the robot has to do three times as much per second.

## 3D scan of the office

Environment Recording with color in 1280x720 on that route (`run_goals.py --world office`), 2.1 GB, built with
`env_reconstruction/host` without looking for objects. Compared with the exact triangles of the office:

| | |
|---|---|
| Build | 18 min on the RTX 4070 Super, 4.8 million dots |
| Dots to the nearest true surface | median 1.8 cm, 90 % below 7.1 cm (after moving the model as one piece by 17 cm and 0.7 deg) |
| Floor | median 1.7 cm, 95 % below 3.7 cm |
| Things between 0.5 and 1.5 m height | median 4.7 cm, 95 % below 19 cm |
| Found camera error | direction 0.3 deg, distances 0.0 cm: the simulated camera has none |
| Floor seen | 385 of the 741 m2 that can be reached in the northern half (52 %) |

Not tested: finding objects, which needs access to SAM 3.

## Not measured yet

- Isaac Sim in the container: needs an Ubuntu host
- Hardware in the loop and comparison with reality (phases 6 and 7): need the robot
