# Plan: simulating Roberta in Isaac Sim

Goal: run the robot's existing software (Isaac ROS, Nav2, SLAM, ToF layer, web UI) against a simulated
robot whose sensors publish the same topics, frames, rates and errors as the real ones.

Status 2026-12-26: phases 1 to 3 work, tested in Isaac Sim on the Windows PC. The code for phases 4 to 8 exists as far
as it is possible without Isaac ROS and the robot; see [Status](#status). Start with [README.md](README.md).

Written from the robot's repositories, its recorded bags, live measurements and the NVIDIA documentation of
2026-12-26 (links in [section 12](#12-sources)).

**Isaac Sim or Isaac ROS?** *Isaac Sim* is the simulator (physics, rendering, sensors). *Isaac ROS* is
the set of GPU packages the robot already runs (cuVSLAM, nvblox, YOLOv8). Here Isaac Sim replaces the
hardware, and the Isaac ROS side stays as it is.

How sure a number is: **[M]** measured on the robot or in its bags, **[C]** from code, URDF or CAD,
**[D]** derived from those, **[A]** assumption that must be checked.

## Status

Numbers in [docs/measurements.md](docs/measurements.md).

| Phase | State |
|---|---|
| 0 PC | GPU memory is fine: 4 to 6 GB with everything, including cuVSLAM and nvblox |
| 1 Driving | done; slip and speed within the limits |
| 2 `base` | done: contract, camera tilt, map and 10 of 10 goals. With a stand-in for `scan_mask`, whose source is only on the robot |
| 3 Motor driver | done; the 10 minutes were run with the mock simulator, mostly standing |
| 4 `depth` | images work and are exact; the ToF layer works in Nav2 (`--nav tof`). nvblox works in Docker Desktop. Open: tuning of the depth noise |
| 5 `full` | done on one PC: cuVSLAM, nvblox and the complete EKF in the robot's own image. Open: `split` |
| 6 `hil` | configuration and instructions only, not tested |
| 7 Reality | `tools/compare_bags.py` is ready; needs recordings and the measurements of section 9 |
| 8 Automation | `tools/run_scenario.sh` and six scenes work. Exploration, Environment Recording and the web UI work, also in NVIDIA's office, hospital and warehouse. Open: random variations, object detection |

What was done differently from the plan:

- **The PC stays on Windows** (decided 2026-12-26): Isaac Sim runs directly on Windows, ROS in Docker. cuVSLAM and nvblox run
  in Docker there too, although NVIDIA does not support it.
- **Robot model:** a script writes the USD directly ([sim/robot.py](sim/robot.py)) instead of Blender, xacro and the URDF importer. The
  sensor poses still come only from the robot's URDF.
- **Tyres:** the friction of PhysX cannot reproduce the turning, so it is computed in [sim/tyres.py](sim/tyres.py)
  ([docs/skid_steer.md](docs/skid_steer.md)).
- **Added:** a mock simulator without GPU, the container `navigation-lite` (the robot's Nav2 configuration without Isaac ROS) and
  a start script.
- **Missing:** world `outdoor`; the launch argument for `scan_mask` in `rplidar`, because its source is not on GitHub (nor is the ToF driver).

## 1. Decisions first

| Topic | Decision | Reason |
|---|---|---|
| Simulator | **Isaac Sim 6.2.0, pinned** | Isaac Sim 6.3 removed ROS 2 Humble and Ubuntu 22.04. The whole robot runs on Humble. Do not upgrade before the robot moves to Jazzy or Lyrical |
| Fallback | Isaac Sim 5.1 | Also supports Humble. The sensor APIs differ, so use it only if 6.2 fails in phase 0 |
| Computer | **PC with the RTX 4070 Super (12 GB)** runs Isaac Sim; the laptop (RTX 5070, 8 GB) is the second computer | 4 GB more GPU memory, and the laptop can take over the robot software (profile `split`) |
| OS of the simulation PC | ~~Ubuntu 22.04, native~~ **Windows 11**, see [Status](#status) | The documented pairing for Humble. Humble on Ubuntu 24.04 is "not supported", and the Windows + WSL2 route is deprecated |
| Robot software | The existing containers, built for x86_64 | Tests the real code and config, not a copy |
| Interface | Simulate at the **driver** boundary | Everything behind the drivers (`scan_mask`, `motor_control`, EKF, ...) runs unmodified |
| Time | Simulated time (`/clock`) everywhere | The PC will not always reach real time |
| ROS domain | **`ROS_DOMAIN_ID=42`** for all simulation work | On domain 0 in the same network, simulated Nav2 commands would reach the real motors |

### The main risk: GPU memory

NVIDIA's minimum for Isaac Sim is an RTX 4080 with 16 GB, plus 32 GB RAM. The RTX 4070 Super has 12 GB and
the RTX 5070 Laptop 8 GB, so **both are below the supported minimum**. The footnote ties the 16 GB to complex
scenes with more than 16 megapixels per frame. This robot needs about 1 megapixel, so a small scene may
well fit into 12 GB. Isaac ROS 3.2 asks for a GPU with 8 GB of its own, which the laptop has.

Order to try: everything on the PC first (simplest). If `full` does not fit, use `split`.

The plan handles this with profiles that can be used independently:

| Profile | Simulated sensors | Software running | Use |
|---|---|---|---|
| `base` | lidar, ToF, IMU, wheels | SLAM, EKF, Nav2 (`USE_VSLAM=false USE_NVBLOX=false`) | Navigation tuning, exploration |
| `depth` | + depth and color | + nvblox | Low obstacles, costmap layers |
| `full` | + stereo infrared | + cuVSLAM | Complete stack |
| `split` | all | Isaac Sim on the PC, Isaac ROS and Nav2 **on the laptop** | If `full` does not fit on the PC |
| `hil` | all | Isaac Sim on the PC, Isaac ROS and Nav2 **on the Jetson** | To measure the real Jetson load |

Phases 0, 5 and 6 contain the measurements that decide which profiles are usable. Object detection is
an add-on to `depth`. Whether it also fits next to `full` has to be measured.

## 2. What has to be simulated

```
            Isaac Sim 6.2 (PC)                        |        robot software (unchanged)
                                                      |
 wheels <- joint targets <- DDSM210 emulator <- pty <-+- motor_control <- /cmd_vel_mux <- joy_to_twist <- Nav2
 wheel speeds ----------->  DDSM210 emulator -> pty --+> motor_control -> /odom_wheel, /wheel_states
 RTX lidar -> /sim/scan ---------> sim_adapter -------+> /scan_raw -> scan_mask -> /scan -> SLAM, costmaps
 3 cameras -> /sim/camera0/... --> sim_adapter -------+> /camera0/... -> cuVSLAM, nvblox, detection, recorder
 IMU -> /sim/imu ----------------> sim_adapter -------+> /camera0/{gyro,accel}/sample -> EKF, camera_tilt
 raycasts -> /sim/tof_hits ------> sim_adapter -------+> /pointcloud -> tof_clearing_layer
 /clock ----------------------------------------------+> all nodes
 ground truth -> /sim/ground_truth/odom  (for evaluation only, never an input of the robot software)
```

`transformations` (URDF, `camera_tilt`), `joy_to_twist` and `scan_mask` run as on the robot. Not started
in simulation: the RealSense driver and its splitter, `rplidar_node`, and the `vl53l5cx` container.

`voice_control` only needs a microphone, so it is out of scope.

### 2.1 Topic contract

This table is the acceptance test of the sensor work. Rates are what the robot really delivers, which
is not always what its config asks for.

| Topic | Type / encoding | Frame | Rate | Consumers |
|---|---|---|---|---|
| `/scan_raw` | LaserScan, 720 rays | `laser` | 10.0 Hz [M] | `scan_mask` |
| `/pointcloud` | PointCloud2, 8x8, x y z float32, NaN = invalid | `tof_frame` | 22.8 Hz [M] (config: 15) | `tof_clearing_layer` |
| `/camera0/gyro/sample` | Imu | `camera0_gyro_optical_frame` | 191-194 Hz [M] | EKF (yaw rate) |
| `/camera0/accel/sample` | Imu | `camera0_accel_optical_frame` | 61-62 Hz [M] (config: 200) | `camera_tilt` |
| `/camera0/realsense_splitter_node/output/infra_1`, `infra_2` | Image `mono8` 640x480 | `camera0_infra1_optical_frame`, `camera0_infra2_optical_frame` | 30 Hz [D] | cuVSLAM |
| `/camera0/infra1/camera_info`, `/camera0/infra2/camera_info` | CameraInfo | same as images | 30 Hz | cuVSLAM |
| `/camera0/realsense_splitter_node/output/depth` | Image `16UC1`, mm, 0 = invalid | `camera0_depth_optical_frame` | 30 Hz [D] | nvblox, recorder |
| `/camera0/depth/camera_info` | CameraInfo | same | 30 Hz | nvblox, recorder |
| `/camera0/color/image_raw` | Image `rgb8` 640x480 or 1280x720 | `camera0_color_optical_frame` | 15 Hz [C] | nvblox, detection via `/image_rect` |
| `/camera0/color/image_raw/compressed` | JPEG, from `image_transport` | same | 15 Hz | recorder, web UI |
| `/camera0/color/camera_info` | CameraInfo | same | 15 Hz | nvblox, detection, recorder |
| `/odom_wheel`, `/wheel_states` | from the real `motor_control` | `odom_wheel` -> `base_link` | 50 Hz [M] | EKF |
| `/tf_static` below `camera0_link` | see 4.3 | | latched | everything using camera frames |
| `/clock` | Clock | | every physics step | all nodes |

Why 30 Hz: the depth module runs at 60 fps with the IR emitter flashing. The splitter sends frames with
the emitter on to `depth` and those with it off to `infra_*`. cuVSLAM's measured 26-29 Hz output fits this.
The simulation publishes the splitter's *outputs* directly, so no emitter metadata has to be faked.

Match the QoS of the real drivers too: sensor data for depth, infrared, IMU and `/pointcloud`, reliable
for color. Confirm with `ros2 topic info -v` on the robot.

## 3. Robot model

### 3.1 Geometry

| Quantity | Value | Source |
|---|---|---|
| Body | 0.290 x 0.190 x 0.1625 m | [C] CAD model |
| Wheel diameter | 0.0745 m | [C] `motor_control.py` |
| Wheelbase / track | 0.21542 / 0.171 m | [C] `l_x`, `l_y` |
| Wheel centers | x = ±0.1077, y = ±0.0855, z = 0.03725 m | [D] |
| Wheel width | about 0.019 m | [D] body width minus track |
| Mass, center of mass | **unknown** | weigh it (section 9) |
| Motors | 4 DDSM210, 210 RPM limit = 0.82 m/s | [C] |

The CAD data confirms the wheel layout: wheelbase + wheel diameter = 0.290 m = CAD length. The comments in
`nav2_nvblox.yaml` say 0.32 x 0.21 m instead, so measure the real outline (antenna, cables, bumper?).

### 3.2 Building the USD

1. Take the visual mesh from `feature_manager/src/feature_manager/web/models/roberta.stl` (52k triangles,
   meters, x forward, origin on the ground at the center). The original `Roberta.stl` has 3.2 million
   triangles and is in mm facing -X: do not import it directly.
2. In Blender, split off the four wheels and move each origin to its wheel center.
3. Write `urdf/roberta_sim.urdf.xacro` in this repo. It takes the sensor joints from
   `transformations/src/roberta/urdf/roberta.urdf` and adds inertia, collision shapes and four
   `continuous` wheel joints named `front_left`, `rear_left`, `rear_right`, `front_right`, the names
   used in `/wheel_states`. The robot's own URDF stays the only source for sensor poses.
4. Collision shapes: a box for the body with its real ground clearance, cylinders for the wheels.
5. Import with the URDF importer, movable base, wheel joints as velocity drives. Keep the frames of fixed
   joints (do not merge them), otherwise the sensor frames disappear.
6. Model the Wi-Fi antenna as a thin cylinder about 9 cm from the lidar at -18 deg in the `laser` frame.
   It was measured at -21.7 to -14.7 deg, and `scan_mask` blanks -23 to -13 deg. This tests the mask.

### 3.3 Skid-steer behavior

The body turns slower than the wheel speeds suggest, because the wheels scrub sideways.
`motor_control` corrects with `yaw_slip_factor = 0.8`. Comparing gyro and encoder yaw in the bags gives:

| Run | Turning in place | Driving curves |
|---|---|---|
| 0027 | 0.82 | 0.76-0.80 |
| 0032 | 0.77 | 0.79-0.80 |
| 0038 | 0.65-0.69 | 0.67-0.68 |

[M] So 0.8 is a fair average, but the value changes, probably with floor and speed (cause not verified).

Calibration in the simulator:

- Turn in place at 0.5, 1 and 2 rad/s and compute `true yaw rate / wheel yaw rate before slip correction`.
- Tune wheel friction until it is 0.75-0.82 on the default floor, then make a second floor material with
  about 0.67.
- Simple friction may not reach these values. If so, try a wheel contact shape with rounded edges, then
  lower friction on the rear wheels. **Do not** move the robot kinematically: wheel slip is one of
  the errors the EKF has to handle.
- Straight driving at 0.5 m/s must match the wheel odometry within 2 %.

## 4. Sensors

### 4.1 RPLIDAR C1

Isaac Sim ships an RPLIDAR **S2E**, not a C1. Create the C1 as a copy of that asset or of
`Example_Rotary_2D`, publish through `RtxLidarROS2PublishLaserScan`, and set:

| Property | Value |
|---|---|
| Pose | URDF joint `base_to_laser`: (0.035, 0.0312, 0.153), yaw -90 deg [C] |
| Scan rate | 10 Hz. `omni:sensor:tickRate` **must equal** `omni:sensor:Core:scanRateBaseHz`, otherwise only partial scans are published |
| Rays | 720 per turn, i.e. 7200 per second [M] |
| Simulated range | 0.05-12 m; the message says 0.15-16 m like the driver [M]. The near limit has to stay below 0.09 m or the antenna is invisible |
| Range noise (std) | 0.8 mm below 0.5 m, 1.1 mm at 0.5-1 m, 3.4 mm at 1-2 m, 15 mm at 2-4 m [M, robot standing still] |

`sim_adapter` then writes the exact layout of the real driver [M]: `angle_min` -3.12414, `angle_max` 3.14159,
`angle_increment` 0.0087145, `range_min` 0.15, `range_max` 16.0, `scan_time` about 0.1, and **`inf` for
rays without return**. The notes for 6.3 list `inf` as new, so expect another value from 6.2.
About 10 % of the rays had no return in the test room.

- Rotate the robot next to a single box to check direction and zero angle. A mirrored scan still looks
  plausible in an empty room.
- Hide the lidar housing from the sensor.
- Give glass, mirrors and black furniture matching non-visual materials, since RTX lidar uses those.

### 4.2 VL53L5CX time-of-flight imager

There is no ready-made asset, and the depth camera model of Isaac Sim is explicitly not meant for ToF
sensors. Use the **physics raycast sensor**, which accepts free ray directions and needs no rendering.

- Mount: `tof_link`, 0.09 m forward, 0.063 m up, 10 deg down [C]. `tof_frame`: z along the line of
  sight, x down, y left.
- 8x8 zones over 45 x 45 deg, 5.625 deg each. Cast 5x5 rays per zone (1600 rays), so a zone
  can see an object that fills only part of it.
- Ray direction for angles (a, b) in `tof_frame`: normalize(-tan a, tan b, 1).
- Zone distance `d` is the **z component** of the hit, not the ray length. Start with the median of the
  hits, later use the strongest group (weight cos(angle) / d²), because the driver reports one target per zone.
- Publish exactly like the driver: `(-d sin a, d sin b, d)`, 8 rows by 8 columns, `is_dense = false`.
- Noise (std): 2 mm below 0.2 m, 5 mm at 0.2-0.4 m, 6 mm at 0.4-1 m [M]. Some zones are much worse (up to
  29 mm at the 90th percentile).
- NaN: 20 % of the zones in the test room [M]. Model it as "no hit within range" plus a dropout probability that
  rises with distance and dark material. An `outdoor` setting blanks the upper rows.
- Rate: every 8th physics step = 22.5 Hz.

Raycasts hit **collision shapes**, not the visible mesh. Shoes, chair bases and cables therefore need
detailed colliders (convex decomposition or SDF), not one box.

### 4.3 RealSense D435i

Isaac Sim ships D455, D457 and D555, but **no D435i**. Their baseline and field of view differ, so
build the camera from the values of this robot's own unit:

| | Resolution | fx / fy | cx / cy | Position relative to `camera0_link` |
|---|---|---|---|---|
| Depth, infra1 | 640x480 | 384.909 | 326.877 / 233.514 [M] | (0, 0, 0) |
| infra2 | 640x480 | same [A] | same [A] | (0, **-0.0502**, 0) [M] |
| Color | 1280x720 | 921.576 / 921.739 | 648.975 / 356.574 [M] | (-0.0006, 0.01482, 0.00029) [M] |
| Color | 640x480 | about 614.4 | about 326 / 238 [D] | same |
| Gyro, accelerometer | | | | (-0.01174, -0.00552, 0.0051) [M] |

All with distortion 0. Each has a `*_frame` and a `*_optical_frame` (rotation quaternion -0.5, 0.5, -0.5, 0.5).
The RealSense driver normally publishes these transforms, so `sim_adapter` has to send them on
`/tf_static`, including the color frame's small rotation (-0.00502, -0.00067, 0.00328, 0.99998).

**Only three renders are needed**: left infrared and depth come from one camera, plus right infrared and color.

- *Infrared:* render color, convert to `mono8`. The emitter is off in these frames, so no dot pattern.
  Both cameras need the same parent, **exactly the same rotation** and the same render tick. cuVSLAM
  refuses pairs whose rotations differ. Anti-aliasing: DLAA rather than DLSS Performance, which smears at 640x480.
- *Depth, step 1:* ideal depth (distance to image plane), converted to `16UC1` in mm, invalid = 0.
- *Depth, step 2:* the stereo model `SingleViewDepthCameraSensor` with baseline 50.2 mm and focal length
  384.9 px. It adds disparity noise and holes at edges. Minimum distance about 0.15 m [D, from 126
  disparities]. Tune against a recording of a flat wall at 0.5, 1, 2 and 3 m.
- *Timing:* infrared and depth alternate on the robot, 1/60 s apart. Offset depth by one render frame.
- *Camera info:* start with a centered principal point in both the render and the message, then add the
  real offset. The message always has to describe the rendered image.
- *Realism, later:* auto exposure, motion blur, darkness, blank walls. Those are the situations in which
  cuVSLAM really loses tracking.

**Camera tilt.** The mount is loose. The URDF says 14.9 deg up, while in run 0036 `camera_tilt` had measured
26 deg [M]. Make the *true* tilt a parameter `camera_tilt_deg` in the simulator and leave the URDF
unchanged. The `camera_tilt` node then has to find it from the simulated accelerometer. The floor
also measures at z = -0.028 m, so the real camera may sit 2.8 cm lower than the URDF says: add
`camera_z_error` for the same purpose.

### 4.4 IMU

- Put the IMU sensor at the gyro/accelerometer pose above and read it every physics step.
- `sim_adapter` splits it: gyro at 180 Hz, accelerometer at 60 Hz, both in the **optical** frame (x right, y down,
  z forward), orientation marked as not provided.
- Noise: accelerometer std 0.013 m/s² at standstill [M]. Gyro: noise density 0.000244 and random walk
  0.0000194, from `vslam.launch.py` [C]. Add a small constant gyro bias.
- Check at standstill with 15 deg tilt: about (0, -9.5, +2.5) m/s² like the real sensor [M]. A wrong
  sign makes `camera_tilt` report nonsense.

### 4.5 Motors and encoders

Run the **unmodified `motor_control` node** against an emulated motor bus:

- `ddsm210_emulator` opens a pseudo terminal and answers the 10-byte frames with CRC8. It handles
  0xA0 (mode) and 0x64 (drive); the reply holds the speed in 0.1 RPM, the position (32768 per turn), temperature and error.
- It answers within 10 ms, since `motor_control` treats later replies as missing.
- Motor IDs: 1 front left, 4 rear left, 2 rear right (inverted), 3 front right (inverted).
- It sends target speeds to `/sim/joint_command` and takes real speeds from `/sim/joint_states`.
- Model a torque limit, a speed ramp and battery voltage: no-load speed = 14 RPM/V, cutout below 9 V. The robot
  still has a 3S pack, so 210 RPM is out of reach (about 155 RPM at 11.1 V).
- Faults that can be switched on: no reply from one motor, overcurrent, power loss.

First step until this works: a small `wheel_bridge` that converts `/cmd_vel_mux` to joint speeds by importing
`twist_to_rpm` from `motor_control.py`, and publishes `/odom_wheel`.

## 5. Time and rates

| | Value | Result |
|---|---|---|
| Physics | **180 Hz** | gyro 180, accelerometer 60 (every 3rd), ToF 22.5 (every 8th) |
| Rendering | **60 Hz** | infrared 30, depth 30 (offset by one frame), color 15, lidar 10 |

All rates divide evenly, which avoids jitter. If the PC is too slow, simulated time simply runs
slower than real time; the message rates *in simulated time* stay correct. Therefore measure with
`ros2 topic hz --use-sim-time`, and record the real-time factor with every test.

Effects to expect:

- `motor_control`, `joy_to_twist` and `camera_tilt` use wall-clock timeouts (0.5, 0.3 and 0.3 s). At a
  real-time factor below about 0.5 they can trigger wrongly. `camera_tilt` needs 30 accelerometer
  samples within about 1 s of wall time, so it needs a factor above 0.5.
- After a reset of the simulation the clock jumps back: restart the robot software as well.

## 6. Changes needed in the other repositories

All of them keep the behavior on the robot as default. They are merged into the main branches.

| Repo | Change |
|---|---|
| all compose files in use | `ROS_DOMAIN_ID: ${ROS_DOMAIN_ID:-0}` and `USE_SIM_TIME: ${USE_SIM_TIME:-false}` |
| `navigation` Dockerfile | `ARG BASE_IMAGE`, default the current aarch64 image. The tag contains a hash, so the x86_64 name is **different**: candidates `x86_64-ros2_humble_f8edad8d48e9aa1b5b240c2374c55d60` (2025-10-06, two days before the robot's image) and `..._f247dd1051869171c3fc53bb35f6b907` (2025-11-07) |
| `navigation` launch | `use_realsense` (default true) to skip the driver and splitter |
| `navigation` launch | `use_sim_time` argument. `False` is hard-coded in `lidar_nav.launch.py` (slam_toolbox and Nav2). EKF, relays, foxglove, cuVSLAM and nvblox do not set it at all. A `SetParameter` at the top should cover them; check the composable nodes with `ros2 param get` |
| `navigation` build | `setup_isaac.sh` clones nvblox from `release-3.2` and builds it; do the same on x86_64. Keep cuVSLAM at the robot's version, `ros-humble-isaac-ros-visual-slam` 3.2.6 |
| `motor_control` | `uart_port` and `use_sim_time` as parameters (port is hard-coded to `/dev/ttyACM0`) |
| `rplidar` | launch argument to start only `scan_mask` |
| `transformations` | `use_sim_time` argument |
| `frontier_exploration` | `use_sim_time` in the start command |
| `object_detection` | same `BASE_IMAGE` change; `RUN_MODE=composite` already uses the existing image topics |
| `feature_manager` (optional) | `use_sim_time`, because goal timestamps must match TF |

Networking: Isaac Sim uses Fast DDS, `navigation` uses CycloneDDS. On this robot topics work across the two,
but **services and actions do not**. The simulator only needs topics, so this is fine. For images, raise
`net.core.rmem_max` on the host, and use the Fast DDS UDP profile from the NVIDIA docs if a container does not
see the simulator.

## 7. Worlds

1. **`calib`**: flat floor, walls at known distances, one box, a textured wall, a ramp. For all sensor checks.
2. **`flat`**: the real home, so simulated and real runs can be compared.
   - Walls: extrude the slam_toolbox map (`navigation/maps/*.png`, 0.03 m per pixel).
   - Furniture: place simple models using the object boxes in `scene.json` and the point cloud `cloud.ply` of the
     scan in `env_reconstruction/models`. The cloud is only a template: points have no surface, so lidar and
     raycasts would pass through.
3. **`obstacles`**: known problem cases from the run logs, one scene each:

| Scene | From | Passes when |
|---|---|---|
| Shoe, 4-8 cm high, on the path | run 0012 | ToF marks it, the robot does not drive onto it |
| Chair with a 3-7 cm high star base | Nov 1 | no contact with the legs |
| Narrow passage | runs 0010, 0011 | drives through without stopping or hugging the wall |
| Low object close beside the robot | run 0009 | turning in place still works |
| Fast turn in front of a blank wall | cuVSLAM spikes | the EKF position does not jump |

4. **`outdoor`** (later): uneven ground, 0.5-2 deg slope, sunlight, ToF dropouts.

To save GPU memory: textures of at most 1K, few lights, no large sample scenes from NVIDIA.

## 8. Phases

Finish each phase before starting the next. Commit after each phase.

### Phase 0: is the PC good enough?

- [x] On the PC, note OS, RAM, GPU memory and driver. Needed: 32 GB RAM, at least 50 GB free SSD, driver 595.58.03 (tested by NVIDIA with 6.2).
- [x] Install Isaac Sim 6.2.0 (Compatibility Checker not run).
- [x] Empty scene and three cameras (2x 640x480 at 30 Hz, 1x at 15 Hz), headless. Note GPU memory and real-time factor.
- [ ] Start in a terminal **without** ROS sourced (this selects the bundled Humble), publish `/clock`, and read it in a Humble container.
      Only for Ubuntu; on Windows `/clock` arrives through the relay.
- [x] Build the `navigation` image for x86_64 and start cuVSLAM and nvblox without data. Note GPU memory.

**Done when** `/clock` arrives and the memory numbers are in `docs/measurements.md`. If simulator +
cuVSLAM + nvblox exceed about 11 GB on the PC, plan `full` as `split` from the start.

### Phase 1: robot that drives

- [x] Section 3: URDF, USD, wheels, `calib` world.
- [x] `wheel_bridge`, `/clock`, `/sim/ground_truth/odom`.
- [x] Calibrate slip (3.3).

**Done when** the gamepad drives the robot, and straight driving and slip are within the limits of 3.3.

### Phase 2: profile `base`

- [x] Lidar, ToF, IMU and `sim_adapter`; static camera transforms.
- [x] `use_sim_time` and `ROS_DOMAIN_ID` changes from section 6.
- [x] Run `transformations`, `scan_mask` (stand-in), `navigation` (as `navigation-lite`) with VSLAM and nvblox off.

**Done when** `check_contract.py` passes for these sensors, `camera_tilt` finds the set tilt within 0.5 deg, the
map of `calib` is correct within 5 cm, and Nav2 reaches 10 of 10 goals.

### Phase 3: real motor driver

- [x] `ddsm210_emulator`, replacing `wheel_bridge`.

**Done when** `motor_control` runs without missed replies for 10 minutes and stops the robot when commands stop.

### Phase 4: profile `depth`

- [x] Depth and color, ideal first, then with the stereo model.
- [x] nvblox and all costmap layers; the first three `obstacles` scenes.

**Done when** the floor produces no obstacles, and the chair base shows up in the local costmap.

### Phase 5: profile `full`

- [x] Stereo infrared, cuVSLAM, complete EKF.
- [ ] If it does not fit on the PC: `split`. Build the x86_64 containers on the laptop, connect both by Gigabit
      Ethernet cable (camera data about 51 MB/s [D]), use domain 42 on both, and the Fast DDS UDP profile. All
      nodes use `/clock` from the PC.
- [ ] `motor_control` and `ddsm210_emulator` stay together on one computer: the pseudo terminal does not work over the network.

**Done when** cuVSLAM tracks at 25 Hz or more (simulated time), and after a 20 m loop the EKF position is within 2 %
of the ground truth.

### Phase 6: hardware in the loop (`hil`)

- [ ] PC and Jetson by **Gigabit Ethernet cable**. The camera data is about 51 MB/s (400 Mbit/s) [D], too much for the robot's Wi-Fi.
- [ ] **Safety:** stop `motor-control`, `rplidar` and `vl53l5cx` on the robot, use domain 42 on both sides, and put the robot on blocks for the first test.
- [ ] Note the Jetson's GPU memory, CPU load and rates, and compare with a real run.

### Phase 7: compare with reality

- [ ] Record the same topics as `BAG_TOPICS` in `navigation/entrypoint.sh`, so `tools/summarize_runs.py` works for both.
- [ ] Drive the same route in the real flat and in `flat`; compare noise, invalid rays, slip, path and clearance.
- [ ] Correct the parameters in `config/`, one change per test.

### Phase 8: automation and extras

- [x] `run_scenario.sh <scene>`: headless, fixed random seed, result as JSON (goal reached, contacts, time, minimum clearance).
- [ ] Run all `obstacles` scenes before each change of the Nav2 config goes to the robot.
- [ ] Vary friction, light, camera tilt and noise at random.
- [x] Frontier exploration, Environment Recording and the web UI in simulation.
- [ ] Object detection in simulation.

## 9. To measure on the real robot

- [ ] Weight with battery, and the center of mass (balance it on an edge, lengthwise and across).
- [ ] Outer dimensions including antenna and cables; ground clearance; wheel width.
- [ ] Height of the camera lens above the floor (explains the 2.8 cm).
- [ ] 10 turns in place, counted by eye, on each floor type: compare with `/odom_wheel`. Confirms the slip value.
- [ ] Speed steps 0 to 0.3 to 0.6 m/s, recording `/wheel_states`: motor ramp.
- [ ] Depth of a flat wall at 0.5, 1, 2 and 3 m, 10 s each.
- [ ] 5 minutes standing still, recording the IMU: bias and noise.
- [ ] `camera_info` of infra1, infra2 and color at 640x480: replaces the [A] and [D] values in 4.3.

## 10. Layout of this repository

```
simulation/
  ISAAC_SIM_PLAN.md, README.md
  config/      sensors.yaml (all numbers from section 4), physics.yaml, contract.yaml, profiles/
  sim/         run_sim.py (starts Isaac Sim), worlds.py, robot.py, tyres.py, lidar.py, tof.py, camera.py, imu.py
  ros/         sim_adapter, ddsm210_emulator, wheel_bridge (ROS 2 Humble packages)
  tools/       check_contract.py, check_isaac.py, mock_sim.py, run_scenario.sh, compare_bags.py, ...
  docker/      sim.sh, compose.sim.yml (starts the existing containers with the simulation settings)
  docs/        setup.md, measurements.md, skid_steer.md
```

- Scenes are built by Python scripts, not clicked together, so changes are visible in Git.
- `sim_adapter` in C++ for the images. Noise is added there with a fixed seed, so it can be changed
  without touching the simulator.
- `check_contract.py` compares type, frame, encoding, size, rate and QoS with section 2.1. Run it
  against the **real robot first**: if it fails there, the contract is wrong.

## 11. Risks

| Risk | Sign | Response |
|---|---|---|
| 12 GB are not enough | out of memory, textures missing | profiles, headless, smaller textures, `split`, `hil` |
| 6.2 and Isaac ROS 3.2 are not an officially tested pair (3.2 was validated with Isaac Sim 4.2 and 4.5) | wrong or missing messages | only standard messages cross the boundary; `check_contract.py`; fallback 5.1 |
| Humble and Ubuntu 22.04 reach end of life in 2027 | no updates | keep the versions pinned; plan the move to Jazzy or Lyrical for robot and simulation together |
| Simulated sensors are too perfect | works in simulation, fails on the robot | measured noise, tilt error, slip variation, phase 7 |
| Simulation commands reach the real robot | the robot moves | domain 42 always, `motor-control` stopped |
| Colliders too coarse | ToF sees boxes instead of shoes | detailed colliders for low objects |

## 12. Sources

- [Isaac Sim 6.3 release notes](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/overview/release_notes.html): end of Humble and Ubuntu 22.04
- [Isaac Sim 6.2 requirements](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html) and [ROS 2 installation](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_ros.html)
- [RTX lidar](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_rtx_lidar.html), [RTX lidar with ROS 2](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/ros2_tutorials/tutorial_series/tutorial_ros2_rtx_lidar.html), [lidar assets](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/assets/usd_assets_nonvisual_sensors.html)
- [Depth sensors](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_camera_depth.html), [depth camera assets](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/assets/usd_assets_depth_sensors.html)
- [Physics raycast sensor](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_physics_raycast.html), [IMU sensor](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_physics_imu.html)
- [Performance handbook](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/reference_material/sim_performance_optimization_handbook.html)
- [Isaac ROS 3.2 getting started](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/index.html), [Isaac ROS release notes](https://nvidia-isaac-ros.github.io/releases/index.html)

Robot values: `/scan_raw` and `/pointcloud` sampled for 15 s at standstill on 2026-12-26; rates from runs 0034, 0036
and 0038; camera calibration from recording 0004 and run 0036; slip from runs 0027, 0032 and 0038 (assuming 15 deg
camera tilt).
