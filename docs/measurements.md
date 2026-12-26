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

About 8 GB are left for cuVSLAM and nvblox. **Their memory is not measured yet** (they need the Isaac ROS image).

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

## Not measured yet

- cuVSLAM and nvblox (phases 4 and 5). CUDA works in Docker on this PC, but NVIDIA does not support Isaac ROS there
- Isaac Sim in the container: needs an Ubuntu host
- Hardware in the loop and comparison with reality (phases 6 and 7): need the robot
