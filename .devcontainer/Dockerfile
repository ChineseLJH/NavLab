FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-c"]

ARG DEBIAN_FRONTEND=noninteractive

# 开发工具与常用算法库
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git gdb clang-format ccache \
    vim tmux htop tree curl wget \
    python3-pip python3-venv python3-colcon-common-extensions \
    python3-numpy python3-scipy python3-matplotlib \
    libpcl-dev libeigen3-dev libopencv-dev libceres-dev \
    libyaml-cpp-dev libboost-all-dev \
    mesa-utils libgl1-mesa-dri x11-apps \
    && rm -rf /var/lib/apt/lists/*

# Gazebo、机器人控制与环境感知
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-{ros2-control,ros2-controllers,gz-ros2-control} \
    ros-jazzy-{xacro,joint-state-publisher-gui} \
    ros-jazzy-{pcl-ros,pcl-conversions,pointcloud-to-laserscan} \
    ros-jazzy-{tf2-tools,tf2-sensor-msgs,cv-bridge} \
    && rm -rf /var/lib/apt/lists/*

# 建图、定位、导航与数据分析
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-{navigation2,nav2-bringup} \
    ros-jazzy-{slam-toolbox,robot-localization} \
    ros-jazzy-{octomap-server,grid-map} \
    ros-jazzy-{rosbag2,rosbag2-storage-mcap,plotjuggler-ros} \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspace