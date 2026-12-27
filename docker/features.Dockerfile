# Frontier Exploration and Environment Recording: what their own Dockerfiles install, plus explore_lite in the version
# and with the patches of the repository frontier_exploration, like on the robot. Needs the image of navigation-lite.
FROM roberta-sim-nav-lite
RUN apt-get update && apt-get install -y --no-install-recommends \
        git ros-humble-rosbag2-storage-mcap ros-humble-topic-tools ros-humble-image-transport-plugins \
    && rm -rf /var/lib/apt/lists/*
COPY --from=exploration src/ros2.repos /workspace/src/
COPY --from=exploration patches /workspace/patches
RUN cd /workspace && vcs import --input src/ros2.repos src && git -C src/m-explore-ros2 apply /workspace/patches/*.patch \
    && . /opt/ros/humble/setup.sh \
    && colcon build --merge-install --packages-select explore_lite explore_lite_msgs \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
