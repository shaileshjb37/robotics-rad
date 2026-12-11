
FROM ros:lyrical-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-paho-mqtt \
    python3-colcon-common-extensions \
    ros-lyrical-ament-cmake \
    ros-lyrical-ament-cmake-python \
    ros-lyrical-geometry-msgs \
    ros-lyrical-std-msgs \
    ros-lyrical-tf2-ros \
    ros-lyrical-sensor-msgs \
    ros-lyrical-ur-description \
    ros-lyrical-ur-moveit-config \
    ros-lyrical-ur-simulation-gz \
    ros-lyrical-moveit \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

COPY . /workspace

RUN /bin/bash -c "source /opt/ros/lyrical/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install"

CMD ["bash"]
