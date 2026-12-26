# navigation-lite plus cuVSLAM and nvblox from NVIDIA's Debian packages: a few GB instead of the Isaac ROS
# image (22 GB compressed). cuVSLAM has the robot's version, 3.2.6. The robot builds nvblox from the source branch
# release-3.2; here it is the package 3.2.5 of the same release.
FROM roberta-sim-nav-lite

RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg ca-certificates \
    && k=/usr/share/keyrings && l=/etc/apt/sources.list.d \
    && curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | gpg --dearmor -o $k/isaac-ros.gpg \
    && curl -fsSL https://repo.download.nvidia.com/jetson/jetson-ota-public.asc -o $k/jetson.asc \
    && curl -fsSL https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/3bf863cc.pub \
        | gpg --dearmor -o $k/cuda.gpg \
    && echo "deb [signed-by=$k/isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-3 jammy release-3.0" > $l/isaac-ros.list \
    && echo "deb [signed-by=$k/jetson.asc] https://repo.download.nvidia.com/jetson/x86_64/jammy r36.4 main" > $l/vpi.list \
    && echo "deb [signed-by=$k/cuda.gpg] https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/ /" > $l/cuda.list \
    && rm -rf /var/lib/apt/lists/*

# The Isaac ROS packages do not declare CUDA and VPI as dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
        cuda-cudart-12-6 cuda-nvtx-12-6 libnpp-12-6 libcublas-12-6 libcusolver-12-6 \
        libcusparse-12-6 libnvjitlink-12-6 libnvvpi3 \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-isaac-ros-visual-slam=3.2.6-* ros-humble-nvblox-ros ros-humble-nvblox-nav2 \
        ros-humble-nvblox-ros-python-utils ros-humble-isaac-ros-launch-utils ros-humble-isaac-ros-image-proc \
        ros-humble-topic-tools ros-humble-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*
