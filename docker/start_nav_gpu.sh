#!/bin/bash
# For navigation-isaac and navigation-cuda: build the packages of the navigation repo outside of the repo, then
# start the robot's own launch file. Differs from the robot's entrypoint.sh only in the camera driver (the
# simulator replaces it) and in the run logs (not written).
set -e
source /opt/ros/humble/setup.bash
# navigation-isaac: realsense-ros and the Isaac ROS sources, compiled as on the robot. The first run of
# setup_isaac.sh changes into isaac_ros_nvblox before it builds, so that is where its result is
for ws in /opt/ros_ws /workspaces/navigation/src/isaac_utils/isaac_ros_nvblox; do
    [ ! -f $ws/install/setup.bash ] || source $ws/install/setup.bash
done
mkdir -p /opt/nav_ws/src
for p in navigation dwb_clearance_critic low_obstacle_layer tof_clearing_layer; do
    ln -sfn "/robot_ws/navigation/src/packages/$p" "/opt/nav_ws/src/$p"
done
cd /opt/nav_ws
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
source /simulation/docker/launch_nav.sh
launch_nav navigation nvblox_nav.launch.py use_realsense:=false use_sim_time:=true \
    use_vslam:="${USE_VSLAM:-false}" use_nvblox:="${USE_NVBLOX:-false}" use_navigation:="${USE_NAVIGATION:-true}" \
    planner:="${NAV_PLANNER:-smac2d}" map_update_interval:="${MAP_UPDATE_INTERVAL:-1.0}"
