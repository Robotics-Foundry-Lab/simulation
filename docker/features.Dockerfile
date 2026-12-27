# Frontier Exploration and Environment Recording: what their own Dockerfiles install, plus explore_lite, which the
# robot clones from the same place (frontier_exploration/src/ros2.repos). Needs the image of navigation-lite.
FROM roberta-sim-nav-lite
RUN apt-get update && apt-get install -y --no-install-recommends \
        git ros-humble-rosbag2-storage-mcap ros-humble-topic-tools ros-humble-image-transport-plugins \
    && rm -rf /var/lib/apt/lists/*
ARG EXPLORE_COMMIT=28efc325a1c8e2b43463656a99fe7b88af0efafe
COPY explore_goal.patch /tmp/
RUN git clone https://github.com/robo-friends/m-explore-ros2.git /workspace/src/m-explore-ros2 \
    && cd /workspace/src/m-explore-ros2 && git checkout $EXPLORE_COMMIT && git apply --recount /tmp/explore_goal.patch \
    && . /opt/ros/humble/setup.sh && cd /workspace \
    && colcon build --merge-install --packages-select explore_lite explore_lite_msgs \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
# A frontier that is still there when the robot has reached it is not chosen again. Both changes: not on the robot yet
RUN printf '\n    blacklist_reached: true\n' >> /workspace/src/m-explore-ros2/explore/config/params.yaml
