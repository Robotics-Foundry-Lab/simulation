#!/bin/bash
# Run one or more worlds from start to score: fresh simulator and SLAM for each, result in results/WORLD.json
#
#   tools/run_scenario.sh [--sim isaac|mock] [--profile base] [--nav lite|tof|isaac] WORLD...
#
# Exits with 1 when a world fails. The worlds are listed in sim/worlds.py.
set -uo pipefail
export MSYS_NO_PATHCONV=1
cd "$(dirname "$0")/.."
options=() worlds=() nav=lite
while [ $# -gt 0 ]; do
    case "$1" in
        --nav) nav=$2; options+=("$1" "$2"); shift 2 ;;
        --*) options+=("$1" "$2"); shift 2 ;;
        *) worlds+=("$1"); shift ;;
    esac
done
[ ${#worlds[@]} -gt 0 ] || { sed -n '2,6s/^# \{0,1\}//p' "$0"; exit 2; }
[ "$nav" = isaac ] && container=navigation || container=navigation-lite
mkdir -p results; chmod a+rwX results
failed=()
trap 'docker/sim.sh down >/dev/null 2>&1' EXIT
for world in "${worlds[@]}"; do
    docker/sim.sh down >/dev/null 2>&1
    rm -f "results/$world.json"
    docker/sim.sh up "${options[@]}" --world "$world" || exit 2
    # From the navigation container: actions need the same middleware on both sides. It has no
    # /simulation when it is the robot's own image, so the files are copied.
    if [ "$container" = navigation ]; then
        docker exec navigation mkdir -p /simulation
        docker cp -q . navigation:/simulation
    fi
    docker exec "$container" bash -c "source /opt/ros/humble/setup.bash
        python3 /simulation/tools/run_goals.py --world $world --startup 240 --json /simulation/results/$world.json"
    status=$?
    [ "$container" = navigation ] && docker cp -q "navigation:/simulation/results/$world.json" results/
    if [ $status -ne 0 ]; then
        failed+=("$world")
        docker compose -f docker/compose.sim.yml --profile '*' logs --no-color > "results/$world.log" 2>&1
        echo "Logs: results/$world.log"
    fi
done
[ ${#failed[@]} -eq 0 ] && echo "All ${#worlds[@]} worlds passed" || { echo "Failed: ${failed[*]}"; exit 1; }
