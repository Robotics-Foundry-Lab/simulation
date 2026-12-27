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

## Start

Setup in [docs/setup.md](docs/setup.md). Then, in Git Bash on Windows:

```bash
docker/sim.sh up --sim windows --nav tof --world calib     # Isaac Sim on Windows, the rest in Docker
docker/sim.sh check                                        # are all topics as on the robot?
docker/sim.sh down
tools/run_scenario.sh --sim windows --nav tof calib shoe    # drive to goals and score with the true position
```

`--sim mock` needs no Isaac Sim. On Ubuntu, leave out `--sim`: Isaac Sim then runs in Docker too (not tested yet).

Everything uses ROS domain **42**, so that no command can reach the real robot in domain 0.

## Contents

| Folder | |
|---|---|
| [config/](config) | all numbers: sensors, body, motors, floors, sensor profiles, topic contract |
| [sim/](sim) | what runs in Isaac Sim: worlds, robot, tyres, sensors; `run_sim.py` starts it |
| [ros/](ros) | ROS packages `sim_adapter`, `ddsm210_emulator`, `wheel_bridge` |
| [docker/](docker) | images, compose file, `sim.sh` |
| [tools/](tools) | mock simulator, checks, calibration, scenarios |

- [ISAAC_SIM_PLAN.md](ISAAC_SIM_PLAN.md): plan and status
- [docs/setup.md](docs/setup.md): also driving by hand, web UI, NVIDIA's environments, recording a 3D scan
- [docs/measurements.md](docs/measurements.md): what was tested, with numbers
- [docs/skid_steer.md](docs/skid_steer.md): turning and tyre friction

Tests: `python -m pytest tests` (no ROS), and all of them in the container:
`docker compose -f docker/compose.sim.yml run --rm sim-ros bash /simulation/tools/run_tests.sh`
