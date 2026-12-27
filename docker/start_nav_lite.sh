#!/bin/bash
# Build the packages of the navigation repo that need no Isaac ROS outside of the repo, then start them
set -e
source /opt/ros/humble/setup.bash
mkdir -p /opt/nav_ws/src
for p in navigation dwb_clearance_critic low_obstacle_layer tof_clearing_layer; do
    ln -sfn "/robot_ws/navigation/src/packages/$p" "/opt/nav_ws/src/$p"
done
cd /opt/nav_ws
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
if [ "${NAV_TOF:-false}" = true ]; then
    python3 /simulation/docker/without_nvblox.py install/share/navigation/config/nav2/nav2_nvblox.yaml
fi
source /simulation/docker/launch_nav.sh
launch_nav /simulation/docker/nav_lite.launch.py use_nvblox:="${NAV_TOF:-false}" planner:="${NAV_PLANNER:-smac2d}" \
    map_update_interval:="${MAP_UPDATE_INTERVAL:-1.0}"
