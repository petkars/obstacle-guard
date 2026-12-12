# ROS 2 Jazzy + Gazebo Harmonic dev image. Useful when the host is on
# Ubuntu 22.04 / Humble, or to reproduce CI exactly.
#
#   docker build -t obstacle-guard:jazzy -f docker/Dockerfile .
#   docker run --rm -it --gpus all -v $PWD:/ws -w /ws obstacle-guard:jazzy
#   (inside) colcon build && colcon test && colcon test-result --verbose
#
# VS Code: "Dev Containers: Reopen in Container" uses .devcontainer/, which
# builds this same image.
#
# --gpus all needs the NVIDIA Container Toolkit on the host.
FROM ros:jazzy

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        python3-pytest python3-yaml python3-matplotlib \
        libgtest-dev gcovr \
    && rm -rf /var/lib/apt/lists/*

# Package dependencies from package.xml, resolved at build time so a fresh
# container can colcon build/test straight away.
COPY src/obstacle_guard/package.xml /tmp/deps/obstacle_guard/package.xml
COPY src/obstacle_guard_sim/package.xml /tmp/deps/obstacle_guard_sim/package.xml
RUN apt-get update \
    && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /tmp/deps --ignore-src -y --rosdistro jazzy \
    && apt-get install -y --no-install-recommends sudo gdb ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/* /tmp/deps

# The noble base image ships a non-root user "ubuntu" (uid 1000), which
# matches the usual host uid, so files written to the mounted repo stay yours.
RUN echo 'ubuntu ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /etc/bash.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /etc/bash.bashrc

ENV NVIDIA_DRIVER_CAPABILITIES=all
WORKDIR /ws
