# Setting up and running the simulation

## Which computer runs what

| | Isaac Sim | ROS part (robot containers, Nav2, adapter) |
|---|---|---|
| **Ubuntu 22.04/24.04, NVIDIA GPU** | in Docker (`--sim isaac`) | in Docker |
| **Windows 11, NVIDIA GPU** | installed directly on Windows (`--sim windows`) | in Docker Desktop |
| No GPU | no | in Docker, with `--sim mock` |

The PC runs Windows. Everything except cuVSLAM and nvblox (`--nav isaac`) was tested there; NVIDIA supports those only on
Linux. Isaac Sim in Docker on Windows does not work: containers on WSL2 get CUDA
but no Vulkan from the GPU (only the CPU renderer `llvmpipe`, checked on 2026-12-26), and NVIDIA does not support
it. A virtual machine with Ubuntu has the same problem. Therefore Isaac Sim runs directly on Windows.

## Ubuntu

1. NVIDIA driver 595.58.03 or newer, Docker, and the
   [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
2. Larger network buffers, otherwise camera images get lost:

   ```bash
   printf 'net.core.rmem_max=33554432\nnet.core.wmem_max=33554432\n' | sudo tee /etc/sysctl.d/60-ros.conf
   sudo sysctl --system
   ```
3. Clone this repository next to the robot's repositories (`navigation`, `motor_control`, `transformations`,
   `joy_to_twist`, `feature_manager`, `frontier_exploration`, `env_reconstruction`), all on `main` (`joy_to_twist`: `humble`). Somewhere else: set `ROBOT_WS` in `docker/.env`.
4. Read [NVIDIA's license](https://docs.isaacsim.omniverse.nvidia.com/latest/common/licenses-isaac-sim.html). If you agree,
   write `ACCEPT_EULA=Y` into `docker/.env`.
5. Start. The first time downloads the image of Isaac Sim and compiles shaders for some minutes.

   ```bash
   docker/sim.sh up --world calib --profile base          # add --gui for the window
   docker/sim.sh check                                    # all topics as on the robot?
   docker/sim.sh logs navigation-lite
   docker/sim.sh down
   ```

## Windows

Isaac Sim runs directly on Windows, everything else in Docker Desktop. Use Git Bash.

1. Clone the repositories as in step 3 for [Ubuntu](#ubuntu), and install Isaac Sim with Python 3.12, on a disk with at least
   50 GB free:

   ```bash
   python -m venv D:/isaacsim-6.2/venv
   D:/isaacsim-6.2/venv/Scripts/python -m pip install "isaacsim[all,extscache]==6.2.0.0" --extra-index-url https://pypi.nvidia.com
   ```
2. Read [NVIDIA's license](https://docs.isaacsim.omniverse.nvidia.com/latest/common/licenses-isaac-sim.html). If you agree, create `docker/.env`:

   ```
   ISAAC_PYTHON=/d/isaacsim-6.2/venv/Scripts/python.exe
   OMNI_KIT_ACCEPT_EULA=YES
   ```
3. Start. The log of Isaac Sim is in `results/isaac.log`.

   ```bash
   docker/sim.sh up --sim windows --world calib      # add --gui for the window
   docker/sim.sh check
   docker/sim.sh down
   ```

ROS does not find its way from Windows into Docker Desktop, so Isaac Sim sends its data to `127.0.0.1:7042`, and the container
`relay` publishes it. With the cameras (`--profile full`) this runs at about half of real time.

`--sim mock` needs neither GPU nor Isaac Sim: a small simulator sends the same topics from exact geometry. It **drives
through obstacles** and says nothing about slip or collisions.

Check the sensors without ROS, after changes in `sim/`:

```bash
D:/isaacsim-6.2/venv/Scripts/python sim/run_sim.py --world calib --profile full --duration 11 --speed 0 \
    --record results/check.npz --drive "2,0,0 3,0.4,0 1,0,0 3,0,1 2,0,0"
python tools/check_isaac.py results/check.npz --profile full
```

Do not start two of them at once: each needs up to 10 GB of RAM while loading.

## Options

| Option | Meaning |
|---|---|
| `--world` | `calib`, `empty`, `shoe`, `chair`, `narrow`, `beside`, `corners` (around a pallet and an office chair), `blank_wall`, `flat` ([sim/worlds.py](../sim/worlds.py)) |
| `--profile` | sensors: `base` (lidar, ToF, IMU), `depth`, `full`, `split`, `hil` ([config/profiles](../config/profiles)) |
| `--nav lite` | the robot's SLAM, EKF and Nav2 configuration without Isaac ROS; small, no GPU, no cameras |
| `--nav tof` | like `lite`, plus the time-of-flight sensor for low obstacles: the robot's `nav2_nvblox.yaml` without the layers that need nvblox or the depth image |
| `--nav isaac` | the robot's `navigation` image for x86_64, with nvblox (`depth`) and cuVSLAM (`full`) |
| `--wheels bridge` | replaces `motor_control` and the emulated motor bus by simple formulas |
| `-- ...` | passed to `run_sim.py`, e.g. `-- --set camera.tilt_deg=15 --set floors.default.friction=0.6` |

`flat` needs a map from `navigation/maps` and a scan from `env_reconstruction/models`, which are not in Git:
`--world flat -- --map NAME --scene /robot_ws/env_reconstruction/models/NAME/scene.json`.

All worlds with a score: `tools/run_scenario.sh --sim isaac calib shoe chair narrow beside blank_wall`
(`--sim windows` on Windows).

## Watching and driving

    docker/sim.sh up --sim windows --world home --nav isaac --profile full --gui
    docker/sim.sh goal 2 0        # m, seen from where the robot started
    docker/sim.sh drive           # with the keyboard

- **Feature manager** (map, 3D map, goals, saving maps): <http://localhost:8080> on Windows, <http://localhost:8081> on
  Ubuntu. It starts together with the navigation; `NO_UI=1` leaves it out, as `tools/run_scenario.sh` does. Its code is
  the unmodified repository. `docker/start_feature_manager.py` adapts the list of features and lets it start, stop and
  recreate only the containers of the simulation. The terminal and switching off are disabled.
  Maps, recordings and 3D models are saved in `results/`, not on the robot.
  - *Navigation*: the switches work like on the robot (`--nav isaac` or `cuda`). The camera color resolution is passed
    on to the simulator (`/sim/color_profile`), which then renders 640x480 or 1280x720. The path planner can
    be chosen too, also with `--nav lite`; `NAV_PLANNER=navfn` or `smac2d` sets it for the start. A new start empties
    the map.
  - **Map**: SLAM redraws the whole map once a second, as on the robot. `MAP_UPDATE_INTERVAL` sets another interval for
    the start, but keep it at 1 s in big worlds (office, hospital, warehouse): with 0.1 s and 400 scans of the office it
    takes more than a CPU core, the position of SLAM comes seconds too late and Nav2 gives up its goals.
  - *Environment Recording* and *Frontier Exploration*: the robot's own start scripts. Exploration is built with
    the patches in `frontier_exploration/patches`. After changes there: `docker compose -f docker/compose.sim.yml build frontier_exploration`.
  - Missing: Object Detection (its image is made for the Jetson); lidar and ToF drivers, which the simulator replaces.
- **Foxglove**: `ws://localhost:8766` on Windows, `ws://localhost:8765` on Ubuntu.
- **Own world**: copy `home` in `sim/worlds.py`.
- **NVIDIA's environments**: `--world office` (31 x 88 m), `hospital` (72 x 41 m) and `warehouse` (32 x 54 m). They have to
  be downloaded once. NVIDIA's extra license allows only own use, unmodified, so they stay out of this repository:

      python tools/get_environment.py Office --accept-license --to D:/isaacsim-6.2/environments             # 0.8 GB
      python tools/get_environment.py Hospital --accept-license --to D:/isaacsim-6.2/environments           # 1.1 GB
      python tools/get_environment.py Simple_Warehouse --accept-license --to D:/isaacsim-6.2/environments   # 0.6 GB

  and `ISAAC_ASSETS=D:/isaacsim-6.2/environments` in `docker/.env`. Without both they go to `assets/generated/isaac`,
  which Isaac Sim in Docker needs. The first start takes about 4 minutes, later ones about 1. Clearance and map error
  are not measured there. Others need an entry like `office` in `sim/worlds.py` with a free place to start and the
  exposure of the cameras.

## Recording a 3D scan

1. `COLOR_PROFILE=1280x720x15 docker/sim.sh up --sim windows --world office --nav isaac --profile full`
2. Start *Environment Recording* in the web UI.
3. Drive. This follows a route of 111 m through the northern half of the office, about 15 minutes:

       docker exec navigation-isaac bash -c 'source /opt/ros/humble/setup.bash && python3 /simulation/tools/run_goals.py --world office'

4. Stop the recording in the web UI. It is in `results/recordings/`.
5. Build the model as for the real robot (README of `env_reconstruction`, in Git Bash on Windows too), and it appears
   under *3D Scans*:

       cd ../env_reconstruction/host && export MSYS_NO_PATHCONV=1
       ./envrec.sh setup            # once
       ./envrec.sh build --robot host.docker.internal:8080 --recording ID --no-objects

   Without `--no-objects` it also looks for furniture, which needs `./envrec.sh login` with your own access to SAM 3.
   The build takes about 20 minutes, much longer while Isaac Sim runs, as both use the GPU. Without it, copy the
   recording by hand and send the model when the simulation runs again:

       cp -r ../../simulation/results/recordings/ID work/
       ./envrec.sh build --bag ID/bag --name Office --no-objects --no-upload
       ./envrec.sh upload --robot host.docker.internal:8080 --recording ID

   On another PC: [README](../README.md#getting-a-recording-onto-another-pc).

## Safety

Everything here runs in ROS domain **42**. The containers refuse to start in domain 0, where the real robot listens.
To look at the topics from another terminal: `export ROS_DOMAIN_ID=42`. Never set the real robot to 42 while
its `motor-control` is running.

## Two computers (`split`)

If the GPU memory is not enough for Isaac Sim, cuVSLAM and nvblox together:

1. Connect both by Gigabit Ethernet cable, step 2 of "Ubuntu" on both. The images need about 400 Mbit/s.
2. PC: `docker/sim.sh up --profile split --nav none`. `motor-control` stays here, because the emulated serial port does
   not work over the network.
3. Laptop: `docker compose -f docker/compose.sim.yml --profile nav up -d` with
   `USE_VSLAM=true USE_NVBLOX=true` in `docker/.env`.

## Hardware in the loop (`hil`)

The Jetson runs the real `navigation` container, the PC everything else.

1. **On the robot, stop the drivers first:** `docker stop motor-control rplidar vl53l5cx`, and put the robot on blocks
   for the first test.
2. Check that nothing drives the motors: `docker ps` on the robot must not list `motor-control`.
3. Connect by Gigabit Ethernet cable, not Wi-Fi.
4. Robot, in `navigation`: `ROS_DOMAIN_ID=42 USE_SIM_TIME=true USE_REALSENSE=false docker compose -f
   .devcontainer/docker-compose.yml up`
5. PC: `docker/sim.sh up --profile hil --nav none`
6. Afterwards, start the robot's containers again **without** these variables, back in domain 0.
