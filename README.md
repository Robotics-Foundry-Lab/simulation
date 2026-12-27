# Simulation of Roberta

Simulates the robot in Isaac Sim 6.2.0. The robot's own ROS 2 software runs unchanged in its containers and gets the
same topics as on the robot, from simulated lidar, time-of-flight sensor, camera, IMU and motors.

```mermaid
flowchart LR
    I["Isaac Sim<br/>(or mock_sim, no GPU)"] -- "/sim/... raw data, /clock" --> A["sim_adapter<br/>noise, exact formats"]
    A -- "/scan, /pointcloud, /camera0/..." --> N["transformations, navigation, ..."]
    N -- "/cmd_vel_mux" --> M["motor_control"]
    M <-- "serial protocol" --> E["ddsm210_emulator"]
    E <-- "wheel speeds" --> I
```

Everything uses ROS domain **42**, so that no command can reach the real robot in domain 0.

- [Using the simulator](#using-the-simulator): [start](#1-start), [drive](#2-drive), [explore](#3-explore-on-its-own),
  [record a 3D scan](#4-record-a-3d-scan), [stop](#5-stop)
- [Getting a recording onto another PC](#getting-a-recording-onto-another-pc)
- [Tests with a score](#tests-with-a-score)
- [Contents](#contents)

## Using the simulator

Install it first: [Windows](docs/setup.md#windows) or [Ubuntu](docs/setup.md#ubuntu). All commands are for the folder of this
repository, on Windows in **Git Bash**, with Docker Desktop running. On Ubuntu, leave out `--sim windows`: Isaac Sim then
runs in Docker too (not tested yet).

### 1. Start

```bash
docker/sim.sh up --sim windows --world home --nav isaac --profile full --gui
```

This starts Isaac Sim, the robot's containers and the robot's web UI. It takes one to a few minutes, longer the first time.
Then open the web UI: <http://localhost:8080> (Ubuntu: <http://localhost:8081>). `docker/sim.sh check` tells whether all
topics are there as on the robot.

| Option | Choose |
|---|---|
| `--world` | `home` (rooms with furniture), `corners` (around a pallet and an office chair), `calib` (simple test room), ... |
| | `office`, `hospital`, `warehouse`: NVIDIA's big environments, which have to be [downloaded once](docs/setup.md#watching-and-driving) |
| `--nav` | `isaac`: everything as on the robot, with nvblox and cuVSLAM (22 GB download) |
| | `tof`: small, no cameras; lidar and time-of-flight sensor avoid obstacles. `lite`: only the lidar |
| `--profile` | the sensors: `full` with all cameras, for `--nav isaac`; `base` without cameras, for `tof` and `lite` |
| `--gui` | shows the window of Isaac Sim; without it the simulation needs less of the GPU |

All options and worlds: [docs/setup.md](docs/setup.md#options). With `full`, the simulation runs at about a third to half of
real time. `--sim mock` needs neither Isaac Sim nor a GPU, but the robot drives through obstacles.

### 2. Drive

- **In the web UI:** set a goal on the map.
- **Goal in the terminal:** `docker/sim.sh goal 2 0` drives to 2 m ahead of the place where the robot started.
- **Keyboard:** `docker/sim.sh drive`, then w/s forward and backward, a/d turn, space stop, q quit

The path planner can be chosen in the web UI, in the options of *Navigation*. Starting Navigation again empties the map.

### 3. Explore on its own

Start *Frontier Exploration* in the web UI. The robot drives to the borders of the map until nothing unexplored is left.
Stop it there too. In worlds with pallets it loses time with goals behind them that it cannot reach
([measurements](docs/measurements.md#obstacles-below-the-lidar)).

### 4. Record a 3D scan

1. Start with sharp colors:

   ```bash
   COLOR_PROFILE=1280x720x15 docker/sim.sh up --sim windows --world office --nav isaac --profile full
   ```
2. Start *Environment Recording* in the web UI.
3. Drive with goals or the keyboard, or start *Frontier Exploration*. Return to places where the robot has been, so that SLAM
   can correct the map.
4. Stop *Environment Recording*. The recording is in `results/recordings/<NNNN>_<date>/`, about 0.1 GB per minute.

The 3D model is built with the page of `env_reconstruction` (`./envrec.sh gui`), here
([docs/setup.md](docs/setup.md#recording-a-3d-scan)) or on another PC, see below.

### 5. Stop

```bash
docker/sim.sh down
```

Recordings, saved maps and 3D models stay in `results/`. If something does not work: `docker/sim.sh logs`, and
`results/isaac.log` for Isaac Sim.

## Getting a recording onto another PC

For example, from the PC with the simulation to a laptop that builds the 3D model. The web UI of the simulation can only be
opened on the PC itself. `tools/share_recordings.py` offers the recordings, and nothing else, to the other devices in the
network. The page of `env_reconstruction` downloads them from there as if it was the robot.

**On the PC with the recording** (Windows)

1. Once: allow the port in the firewall, only for the own network. In PowerShell **as administrator**:

   ```powershell
   New-NetFirewallRule -DisplayName "Roberta recordings" -Direction Inbound -Protocol TCP -LocalPort 8080 -RemoteAddress LocalSubnet -Action Allow
   ```
2. Stop the simulation, which uses the same port. Then start the server with any Python 3, and leave the window open:

   ```bash
   D:/isaacsim-6.2/venv/Scripts/python tools/share_recordings.py
   ```
3. Look up the address of this PC: `ipconfig`, "IPv4 Address", for example `192.168.0.10`.

**On the other PC**, in the same network

1. In `env_reconstruction/host`: `./envrec.sh setup` (only the first time), then `./envrec.sh gui`.
2. Open <http://localhost:8090>, enter the address with the port under *Robot*, for example `192.168.0.10:8080`, and click
   *Connect*.
3. Select the recording and click *Download*.
4. Continue with *Camera path* and *Point cloud*. For big worlds or a GPU with little memory, use a larger dot spacing, for
   example 0.03. The model is then under *3D view*. *Upload* does not work with this server.

Stop the server with Ctrl+C afterwards: as long as it runs, everybody in the network can download the recordings.

| Problem | |
|---|---|
| The page does not connect | Open `http://192.168.0.10:8080/api/reconstruction` (with your address) in the browser of the other PC. If the recordings are not listed there, check the firewall rule and the address |
| No common network | Copy the whole folder of the recording to `env_reconstruction/host/work/`, without renaming it. The page then shows it as downloaded. A USB stick needs exFAT or NTFS, because the files can be larger than 4 GB |

Remove the firewall rule again: `Remove-NetFirewallRule -DisplayName "Roberta recordings"`, as administrator.

## Tests with a score

```bash
tools/run_scenario.sh --sim windows --nav isaac --profile full shoe chair narrow beside corners
```

Starts each world, drives to its goals and compares with the true position: goals reached, contacts, smallest gap, error of the
map. Stop the simulation before. Results so far: [docs/measurements.md](docs/measurements.md).

The tests of the code: `python -m pytest tests` (no ROS), and all of them in the container:
`docker compose -f docker/compose.sim.yml run --rm sim-ros bash /simulation/tools/run_tests.sh`

## Contents

| Folder | |
|---|---|
| [config/](config) | all numbers: sensors, body, motors, floors, sensor profiles, topic contract |
| [sim/](sim) | what runs in Isaac Sim: worlds, robot, tyres, sensors; `run_sim.py` starts it |
| [ros/](ros) | ROS packages `sim_adapter`, `ddsm210_emulator`, `wheel_bridge` |
| [docker/](docker) | images, compose file, `sim.sh` |
| [tools/](tools) | mock simulator, checks, calibration, scenarios, sharing recordings |

- [ISAAC_SIM_PLAN.md](ISAAC_SIM_PLAN.md): plan and status
- [docs/setup.md](docs/setup.md): also driving by hand, web UI, NVIDIA's environments, recording a 3D scan
- [docs/measurements.md](docs/measurements.md): what was tested, with numbers
- [docs/skid_steer.md](docs/skid_steer.md): turning and tyre friction
