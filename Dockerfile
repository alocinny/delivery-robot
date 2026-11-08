FROM ros:jazzy-ros-base-noble@sha256:8eed0a4669bbf43ee331878a4c39bd8ebddea8e3312a58b4fae8edb14526b617
RUN sed -i 's|http://packages.ros.org|https://packages.ros.org|g' /etc/apt/sources.list.d/ros2.sources \
    && apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-pytest python3-yaml \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
    ros-jazzy-rviz2 ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-teleop-twist-keyboard ros-jazzy-launch-testing-ament-cmake \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
