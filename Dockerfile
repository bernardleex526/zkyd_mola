FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-lc"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions python3-pip \
    python3-pytest python3-rosdep python3-yaml \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pcl-ros \
    ros-humble-tf2-ros && rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
COPY . /workspace/src/zkyd_mola
RUN source /opt/ros/humble/setup.bash && \
    rosdep update && rosdep install --from-paths src/zkyd_mola --ignore-src -r -y --rosdistro humble
CMD ["bash"]
