FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-c"]

ARG DEBIAN_FRONTEND=noninteractive

# 开发工具与常用算法库
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git gdb clang-format ccache pybind11-dev \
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
    ros-jazzy-{navigation2,nav2-bringup,nav2-mppi-controller,nav2-constrained-smoother} \
    ros-jazzy-{slam-toolbox,robot-localization} \
    ros-jazzy-{octomap-server,grid-map} \
    ros-jazzy-{rosbag2,rosbag2-storage-mcap,plotjuggler-ros} \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# GLIM GPU 依赖单独解包，不注册全局 GTSAM 或 CUDA 库。
ARG ENABLE_GLIM=1
ENV NAVLAB_GLIM_ROOT=/opt/navlab/glim
COPY scripts/prepare_glim.sh /tmp/prepare_glim.sh
RUN case "$ENABLE_GLIM" in \
        1) bash /tmp/prepare_glim.sh ;; \
        0) true ;; \
        *) echo "ENABLE_GLIM must be 0 or 1" >&2; exit 1 ;; \
    esac && rm /tmp/prepare_glim.sh

# The Noble image provides ubuntu. Dev Containers aligns its UID with the host.
USER ubuntu
RUN mkdir -p /home/ubuntu/.gz /home/ubuntu/.cache/ccache \
    && echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc
WORKDIR /workspace
