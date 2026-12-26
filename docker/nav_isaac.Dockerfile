# The robot's navigation image plus the Isaac ROS sources that navigation/setup_isaac.sh clones and compiles
# (nvblox, release-3.2). Base: the image of the unchanged navigation/.devcontainer/Dockerfile, built for x86_64.
# Compiled in the image and not in the mounted repository, so that stays clean. "navigation" is that repository
# (additional_contexts in compose.sim.yml).
FROM roberta-sim-navigation-base

# nvblox needs about 3 GB of RAM per compiler process
ENV MAKEFLAGS=-j4
COPY --from=navigation setup_isaac.sh /workspaces/navigation/
RUN source /opt/ros/humble/setup.bash && source /opt/ros_ws/install/setup.bash \
    && git config --global --add safe.directory '*' && bash /workspaces/navigation/setup_isaac.sh

# robot_localization is newer than the ROS packages in NVIDIA's image and needs their current library
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-diagnostic-updater \
    && rm -rf /var/lib/apt/lists/*
