#!/bin/bash
# Adapter plus the drive: WHEELS=emulator (real motor_control on the emulated bus) or bridge
set -e
case "${WHEELS:=emulator}" in
    emulator) ros2 run ddsm210_emulator ddsm210_emulator --ros-args -p link:="${MOTOR_PORT:-/dev/ttyDDSM210}" & ;;
    bridge) ros2 run wheel_bridge wheel_bridge & ;;
    *) echo "WHEELS=${WHEELS}: expected emulator or bridge" >&2; exit 1 ;;
esac
ros2 launch sim_adapter sim_adapter.launch.py \
    profile:="${SIM_PROFILE:-base}" scan_mask_standin:="${SCAN_MASK_STANDIN:-true}" &
trap 'kill $(jobs -p) 2>/dev/null; wait' TERM INT
wait -n         # one of them ended: stop the container instead of running half
kill $(jobs -p) 2>/dev/null || true
wait
exit 1
