FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    ros-jazzy-behaviortree-cpp \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-xacro \
    python3-matplotlib \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc