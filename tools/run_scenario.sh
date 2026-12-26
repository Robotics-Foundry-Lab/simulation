#!/bin/bash
# Run one or more worlds from start to score: fresh simulator and SLAM for each, result in results/WORLD.json
#
#   tools/run_scenario.sh [--sim isaac|mock] [--profile base] [--nav lite|tof|cuda|isaac] [--gui] WORLD...
#
# Exits with 1 when a world fails. The worlds are listed in sim/worlds.py.
set -uo pipefail
export MSYS_NO_PATHCONV=1
cd "$(dirname "$0")/.."
options=() worlds=() nav=lite profile=base
while [ $# -gt 0 ]; do
    case "$1" in
        --nav) nav=$2; options+=("$1" "$2"); shift 2 ;;
        --profile) profile=$2; options+=("$1" "$2"); shift 2 ;;
        --gui) options+=("$1"); shift ;;
        --*) options+=("$1" "$2"); shift 2 ;;
        *) worlds+=("$1"); shift ;;
    esac
done
[ ${#worlds[@]} -gt 0 ] || { sed -n '2,6s/^# \{0,1\}//p' "$0"; exit 2; }
case "$nav" in cuda|isaac) container=navigation-$nav ;; *) container=navigation-lite ;; esac
mkdir -p results; chmod a+rwX results
failed=()
export NO_UI=1             # the web UI costs time and is not needed for a score
trap 'docker/sim.sh down >/dev/null 2>&1' EXIT
for world in "${worlds[@]}"; do
    docker/sim.sh down >/dev/null 2>&1
    rm -f "results/$world.json"
    docker/sim.sh up "${options[@]}" --world "$world" || exit 2
    # From the navigation container: actions need the same middleware on both sides
    docker exec "$container" bash -c "source /opt/ros/humble/setup.bash
        if [ $container-$profile = navigation-$nav-full ]; then      # compare cuVSLAM with the ground truth
            until [ -f /opt/nav_ws/install/setup.bash ]; do sleep 1; done; source /opt/nav_ws/install/setup.bash
            python3 /simulation/tools/check_vslam.py --json /simulation/results/${world}_vslam.json \
                --raw /simulation/results/${world}_vslam.npz & vslam=\$!
            trap 'kill \$vslam; wait \$vslam' EXIT
        fi
        python3 /simulation/tools/run_goals.py --world $world --startup 240 --json /simulation/results/$world.json"
    status=$?
    if [ $status -ne 0 ]; then
        failed+=("$world")
        docker compose -f docker/compose.sim.yml --profile '*' logs --no-color > "results/$world.log" 2>&1
        echo "Logs: results/$world.log"
    fi
done
[ ${#failed[@]} -eq 0 ] && echo "All ${#worlds[@]} worlds passed" || { echo "Failed: ${failed[*]}"; exit 1; }
