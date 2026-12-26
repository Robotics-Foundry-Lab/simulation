#!/bin/bash
set -e
# Simulated commands must never reach the real robot, which listens on domain 0
if [ "${ROS_DOMAIN_ID:-0}" = "0" ]; then
    echo "ROS_DOMAIN_ID is ${ROS_DOMAIN_ID:-not set}: refusing to start, the real robot uses domain 0" >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source /opt/sim_ws/install/setup.bash
exec "$@"
