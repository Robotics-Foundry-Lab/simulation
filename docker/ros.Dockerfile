# ROS side of the simulation: sim_adapter, ddsm210_emulator, wheel_bridge, mock simulator and tools.
# Ubuntu 22.04 + Humble, like the robot. Build context: this repository.
FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-serial python3-pytest python3-transforms3d \
        ros-humble-compressed-image-transport ros-humble-image-transport \
        ros-humble-nav2-msgs ros-humble-rosbag2-storage-mcap ros-humble-tf-transformations \
        ros-humble-rmw-cyclonedds-cpp ros-humble-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

ENV SIM_ROOT=/simulation ROBOT_WS=/robot_ws PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
COPY ros/src /opt/sim_ws/src
# The tests are built too, so tools/run_tests.sh needs no compiler run
RUN . /opt/ros/humble/setup.sh && cd /opt/sim_ws \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
COPY docker/ros_entrypoint.sh /ros_entrypoint_sim.sh
ENTRYPOINT ["bash", "/ros_entrypoint_sim.sh"]
CMD ["bash"]
