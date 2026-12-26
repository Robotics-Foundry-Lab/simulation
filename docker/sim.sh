#!/bin/bash
# Start the simulation in Docker (Ubuntu; with --sim mock also Windows from Git Bash or WSL).
#
#   docker/sim.sh up [--sim isaac|mock] [--world calib] [--profile base] [--nav lite|isaac|none]
#                    [--wheels emulator|bridge] [--gui] [-- more arguments for run_sim.py]
#   docker/sim.sh down | logs [service] | check
#
# "check" compares all topics with the contract of the profile (config/contract.yaml).
set -euo pipefail
export MSYS_NO_PATHCONV=1
# Only used by a window; set, so that compose does not warn about them
export DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" PULSE_SERVER="${PULSE_SERVER:-}"
cd "$(dirname "$0")/.."
FILE=docker/compose.sim.yml
ALL=(--profile isaac --profile mock --profile robot --profile nav --profile nav-lite)
[ -f docker/.env ] && { set -a; source docker/.env; set +a; }

fail() { echo "$*" >&2; exit 1; }
usage() { sed -n '2,8s/^# \{0,1\}//p' "$0"; exit "${1:-0}"; }

check_isaac_host() {
    # Isaac Sim needs Vulkan ray tracing, which containers on WSL2/Docker Desktop do not get
    if [ "$(uname -s)" != Linux ] || grep -qi microsoft /proc/version; then
        fail "Isaac Sim in Docker needs an Ubuntu host: NVIDIA does not support Windows/WSL2.
Here use --sim mock, or Isaac Sim installed on Windows (docs/setup.md)."
    fi
    command -v nvidia-smi >/dev/null || fail "No NVIDIA driver found (nvidia-smi is missing)."
    docker info 2>/dev/null | grep -q nvidia || fail "NVIDIA Container Toolkit is missing (docs/setup.md)."
    [ "${ACCEPT_EULA:-}" = Y ] || fail "Read NVIDIA's license, https://docs.isaacsim.omniverse.nvidia.com/latest/common/licenses-isaac-sim.html,
and if you agree write ACCEPT_EULA=Y into docker/.env."
    # The container runs as user 1234 and must be able to write its caches and the generated textures
    local cache="${ISAAC_CACHE:-$HOME/docker/isaac-sim}"
    if [ ! -d "$cache" ]; then
        mkdir -p "$cache"/{cache/main,cache/computecache,cache/kit,logs,config,data,pkg}
        echo "The cache in $cache has to belong to user 1234 of the container:"
        sudo chown -R 1234:1234 "$cache"
    fi
    mkdir -p assets/generated results
    chmod a+rwX assets/generated results
}

up() {
    local sim=isaac nav=lite gui=
    export WORLD=calib SIM_PROFILE=base WHEELS=emulator SIM_ARGS=
    while [ $# -gt 0 ]; do
        case "$1" in
            --sim) sim=$2; shift 2 ;;
            --world) WORLD=$2; shift 2 ;;
            --profile) SIM_PROFILE=$2; shift 2 ;;
            --nav) nav=$2; shift 2 ;;
            --wheels) WHEELS=$2; shift 2 ;;
            --gui) gui=1; shift ;;
            --) shift; SIM_ARGS="$*"; break ;;
            *) usage 1 ;;
        esac
    done
    [ -f "config/profiles/$SIM_PROFILE.yaml" ] || fail "Unknown profile $SIM_PROFILE"
    local use=()
    case "$sim" in
        isaac) check_isaac_host; use+=(--profile isaac) ;;
        mock) use+=(--profile mock) ;;
        *) fail "--sim isaac or mock" ;;
    esac
    if [ -n "$gui" ]; then
        [ "$sim" = isaac ] || fail "--gui needs --sim isaac"
        SIM_ARGS="--gui $SIM_ARGS"
        xhost +si:localuser:"$(id -un 1234 2>/dev/null || echo '#1234')" >/dev/null
    fi
    case "$nav" in
        lite)
            # Without cuVSLAM and nvblox there is nobody to use the cameras, but they do no harm
            use+=(--profile nav-lite) ;;
        isaac)
            use+=(--profile nav)
            case "$SIM_PROFILE" in
                depth) export USE_NVBLOX=true ;;
                full|split|hil) export USE_NVBLOX=true USE_VSLAM=true ;;
            esac ;;
        none) ;;
        *) fail "--nav lite, isaac or none" ;;
    esac
    # bridge replaces motor_control; both would answer to the same topics
    local services=()
    if [ "$WHEELS" = emulator ]; then
        use+=(--profile robot)
    else
        services=(sim-ros transformations joy_to_twist)
        [ "$sim" = isaac ] && services+=(isaac-sim) || services+=(mock-sim)
        case "$nav" in lite) services+=(navigation-lite) ;; isaac) services+=(navigation) ;; esac
        use+=(--profile robot)
    fi
    docker compose -f $FILE "${use[@]}" up -d "${services[@]}"
    echo "Running in ROS domain 42. Stop with docker/sim.sh down"
}

case "${1:-}" in
    up) shift; up "$@" ;;
    down) docker compose -f $FILE "${ALL[@]}" down ;;
    logs) shift; docker compose -f $FILE "${ALL[@]}" logs -f --tail 50 "$@" ;;
    check)
        docker compose -f $FILE exec sim-ros bash -c \
            'source /opt/ros/humble/setup.bash && python3 /simulation/tools/check_contract.py --profile $SIM_PROFILE' ;;
    *) usage ;;
esac
