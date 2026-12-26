#!/bin/bash
# Start the simulation in Docker (Ubuntu; on Windows from Git Bash with --sim windows or mock).
#
#   docker/sim.sh up [--sim isaac|windows|mock] [--world calib] [--profile base] [--nav lite|tof|cuda|isaac|none]
#                    [--wheels emulator|bridge] [--gui] [-- more arguments for run_sim.py]
#   docker/sim.sh goal X Y [YAW]     send the robot there: m and degrees, seen from where it started
#   docker/sim.sh drive              drive with the keyboard
#   (map and goals in the browser: http://localhost:8080 on Windows, :8081 on Ubuntu)
#   docker/sim.sh down | logs [service] | check
#
# --sim windows: Isaac Sim runs directly on Windows (ISAAC_PYTHON in docker/.env), everything else in Docker.
# --nav lite: only the lidar avoids obstacles; tof: also the time-of-flight sensor; cuda: with nvblox (profile
#   depth) and cuVSLAM (full), small image; isaac: the same, built like on the robot (22 GB download).
# "check" compares all topics with the contract of the profile (config/contract.yaml).
set -euo pipefail
export MSYS_NO_PATHCONV=1
# Only used by a window; set, so that compose does not warn about them
export DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" PULSE_SERVER="${PULSE_SERVER:-}"
cd "$(dirname "$0")/.."
FILE=docker/compose.sim.yml
ALL=(--profile windows --profile isaac --profile mock --profile robot --profile nav-isaac --profile nav-cuda --profile nav-lite --profile ui --profile features)
[ -f docker/.env ] && { set -a; source docker/.env; set +a; }

fail() { echo "$*" >&2; exit 1; }
usage() { sed -n '2,14s/^# \{0,1\}//p' "$0"; exit "${1:-0}"; }

check_isaac_host() {
    # Isaac Sim needs Vulkan ray tracing, which containers on WSL2/Docker Desktop do not get
    if [ "$(uname -s)" != Linux ] || grep -qi microsoft /proc/version; then
        fail "Isaac Sim in Docker needs an Ubuntu host: NVIDIA does not support Windows/WSL2.
Here use --sim windows or --sim mock (docs/setup.md)."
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

start_windows() {
    mkdir -p results
    # shellcheck disable=SC2086
    PYTHONDONTWRITEBYTECODE=1 PYTHONUTF8=1 "$ISAAC_PYTHON" -u sim/run_sim.py --relay \
        --world "$WORLD" --profile "$SIM_PROFILE" $SIM_ARGS > results/isaac.log 2>&1 < /dev/null &
    echo $! > results/isaac.pid
    echo "Isaac Sim is starting, log: results/isaac.log"
}

stop_windows() {
    [ -f results/isaac.pid ] || return 0
    # Without the containers the relay breaks and Isaac Sim ends by itself; this is for a hanging one
    local pid; pid=$(cat results/isaac.pid)
    for _ in $(seq 15); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    kill "$pid" 2>/dev/null || true
    rm -f results/isaac.pid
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
        windows)
            [ -n "${ISAAC_PYTHON:-}" ] || fail "Set ISAAC_PYTHON in docker/.env (docs/setup.md)"
            [ "${OMNI_KIT_ACCEPT_EULA:-}" = YES ] || fail "Read NVIDIA's license, https://docs.isaacsim.omniverse.nvidia.com/latest/common/licenses-isaac-sim.html,
and if you agree write OMNI_KIT_ACCEPT_EULA=YES into docker/.env."
            use+=(--profile windows) ;;
        mock) use+=(--profile mock) ;;
        *) fail "--sim isaac, windows or mock" ;;
    esac
    if [ -n "$gui" ]; then
        [ "$sim" != mock ] || fail "--gui needs Isaac Sim"
        SIM_ARGS="--gui $SIM_ARGS"
        [ "$sim" = windows ] || xhost +si:localuser:"$(id -un 1234 2>/dev/null || echo '#1234')" >/dev/null
    fi
    case "$nav" in
        lite)
            # Without cuVSLAM and nvblox there is nobody to use the cameras, but they do no harm
            use+=(--profile nav-lite) ;;
        tof) export NAV_TOF=true; use+=(--profile nav-lite) ;;
        cuda|isaac)
            use+=(--profile "nav-$nav")
            # The image is built on top of others, which compose does not build by itself
            local base=roberta-sim-nav-lite services_base=(navigation-lite) service
            [ "$nav" = cuda ] || { base=roberta-sim-navigation-base; services_base=(isaac-ros-x86 navigation-base); }
            docker image inspect $base >/dev/null 2>&1 \
                || for service in "${services_base[@]}"; do docker compose -f $FILE build "$service"; done
            case "$SIM_PROFILE" in
                depth) export USE_NVBLOX=true ;;
                full|split|hil) export USE_NVBLOX=true USE_VSLAM=true ;;
            esac ;;
        none) ;;
        *) fail "--nav lite, tof, cuda, isaac or none" ;;
    esac
    # bridge replaces motor_control; both would answer to the same topics
    local services=()
    if [ "$WHEELS" = emulator ]; then
        use+=(--profile robot)
    else
        services=(sim-ros transformations joy_to_twist)
        case "$sim" in isaac) services+=(isaac-sim) ;; mock) services+=(mock-sim) ;;
            windows) services+=(relay relay-port) ;; esac
        case "$nav" in lite|tof) services+=(navigation-lite) ;; cuda|isaac) services+=("navigation-$nav") ;; esac
        use+=(--profile robot)
    fi
    if [ "$nav" != none ] && [ -z "${NO_UI:-}" ]; then
        case "$nav" in lite|tof) export NAV_CONTAINER=navigation-lite ;; *) export NAV_CONTAINER=navigation-$nav ;; esac
        [ "$sim" != windows ] || export FOXGLOVE_PORT=8766
        use+=(--profile ui)
        [ ${#services[@]} -eq 0 ] || services+=(feature-manager)
        docker image inspect roberta-sim-ros >/dev/null 2>&1 || docker compose -f $FILE build sim-ros
        docker image inspect roberta-sim-nav-lite >/dev/null 2>&1 || docker compose -f $FILE build navigation-lite
        mkdir -p results/recordings results/models
        # Only created: the web UI starts them
        docker compose -f $FILE --profile features create frontier_exploration env_reconstruction
    fi
    docker compose -f $FILE "${use[@]}" up -d "${services[@]}"
    [ "$sim" != windows ] || start_windows
    [ -z "${NAV_CONTAINER:-}" ] || echo "Map and goals: http://localhost:$([ "$sim" = windows ] && echo 8080 || echo 8081)"
    echo "Running in ROS domain 42. Stop with docker/sim.sh down"
}

in_navigation() {
    # drive.py in the running navigation container: actions need the same middleware as Nav2
    local container tty=()
    container=$(docker ps --format '{{.Names}}' | grep -m1 '^navigation-') || fail "No navigation is running (docker/sim.sh up)"
    [ ! -t 0 ] || tty=(-it)
    local run=(docker exec "${tty[@]}" "$container" bash -c \
        'source /opt/ros/humble/setup.bash && exec python3 /simulation/tools/drive.py "$@"' drive "$@")
    # The terminal of Git Bash is none for Windows programs without winpty
    if [ ${#tty[@]} -gt 0 ] && [ "${TERM_PROGRAM:-}" = mintty ]; then winpty "${run[@]}"; else "${run[@]}"; fi
}

case "${1:-}" in
    goal) in_navigation "$@" ;;
    drive) in_navigation keys ;;
    up) shift; up "$@" ;;
    down) docker compose -f $FILE "${ALL[@]}" down; stop_windows ;;
    logs) shift; docker compose -f $FILE "${ALL[@]}" logs -f --tail 50 "$@" ;;
    check)
        docker compose -f $FILE exec sim-ros bash -c \
            'source /opt/ros/humble/setup.bash && python3 /simulation/tools/check_contract.py --profile $SIM_PROFILE' ;;
    *) usage ;;
esac
