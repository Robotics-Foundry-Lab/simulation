# The robot's SLAM + EKF + Nav2 configuration without Isaac ROS (profile base: no cuVSLAM, no nvblox).
# About 2 GB instead of the Isaac ROS image, and needs no GPU.
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
        ros-humble-robot-localization ros-humble-rmw-cyclonedds-cpp python3-numpy \
    && rm -rf /var/lib/apt/lists/*
