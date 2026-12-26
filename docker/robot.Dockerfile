# Image for the robot's small containers (motor_control, transformations, joy_to_twist) in simulation:
# their own base image plus what their setup.sh installs with rosdep, so a new container is ready to run.
FROM althack/ros2:humble-dev
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-serial python3-transforms3d ros-humble-tf-transformations ros-humble-joy-linux \
    && rm -rf /var/lib/apt/lists/*
