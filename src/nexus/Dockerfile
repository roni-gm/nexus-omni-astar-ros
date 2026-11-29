FROM osrf/ros:noetic-desktop-full-focal

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Asia/Jakarta

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-gmapping \
    ros-noetic-navigation \
    ros-noetic-teleop-twist-keyboard \
    ros-noetic-rplidar-ros \
    ros-noetic-costmap-2d \
    python3-rosdep \
    python3-catkin-tools \
    python3-pip \
    build-essential \
    cmake \
    git \
    nano \
    gdb \
    x11-apps \
    mesa-utils \
    clang \
    clang-format \
    && rm -rf /var/lib/apt/lists/*

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
    && echo 'if [ -f /workspace/devel/setup.bash ]; then source /workspace/devel/setup.bash; fi' >> /root/.bashrc

WORKDIR /workspace

CMD ["/bin/bash"]