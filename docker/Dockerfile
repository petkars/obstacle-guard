# ROS 2 Jazzy + Gazebo Harmonic dev image. Useful when the host is on
# Ubuntu 22.04 / Humble, or to reproduce CI exactly.
#
#   docker build -t obstacle-guard -f docker/Dockerfile .
#   docker run --rm -it --gpus all -v $PWD:/ws -w /ws obstacle-guard
#   (inside) colcon build && colcon test && RUN_SIM_TESTS=1 python3 -m pytest src/obstacle_guard_sim/test -v
#
# --gpus all needs the NVIDIA Container Toolkit on the host.
FROM ros:jazzy

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        python3-pytest python3-yaml python3-matplotlib \
        libgtest-dev gcovr \
    && rm -rf /var/lib/apt/lists/*

ENV NVIDIA_DRIVER_CAPABILITIES=all
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc
WORKDIR /ws
