#!/bin/bash
# All tests that need no GPU. In the ROS container:
#   docker compose -f docker/compose.sim.yml run --rm sim-ros bash /simulation/tools/run_tests.sh
set -eo pipefail
cd "${SIM_ROOT:-/simulation}"
/opt/sim_ws/build/sim_adapter/test_models | tail -n 4
python3 -m pytest -q -p no:cacheprovider tests ros/src/ddsm210_emulator/test
