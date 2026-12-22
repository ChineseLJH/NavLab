# LiDAR 仿真实验

`simulation` 分支用于学习三维点云处理、栅格建图和自主导航。实机驱动与 Jetson 部署配置保留在 `main` 分支。

第一阶段计划让理想三维雷达随简化平台在 Gazebo 中运动，使用仿真真值对齐多帧点云，在 RViz 中观察结果，并用 rosbag2 录制可重复回放的数据。后续再加入地面分割、障碍物提取和 Nav2 闭环导航。

## 启动开发环境

在 VS Code 中打开仓库根目录，执行 **Dev Containers: Reopen in Container**。当前配置使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic，面向支持 NVIDIA Container Toolkit 和 X11 的 Linux 主机。请确保宿主机有 `~/Datasets` 目录，且 VS Code 能读取 `DISPLAY` 和 `XAUTHORITY`。

容器内工作区为 `/workspace`，ROS 域编号为 `30`。在容器终端检查渲染设备并打开 Gazebo 自带的空场景。

```bash
glxinfo -B | grep 'OpenGL renderer'
gz sim empty.sdf
```

另开容器终端运行 `rviz2`。这一步只检查图形环境，空场景中尚无雷达。

## 项目框架

从 [Gazebo 场景实验](src/navlab_simulation/README.md) 开始，学习 SDF、碰撞与现成模型导入。其余模块按学习进度逐步实现。

```text
src/
├── navlab_bringup/       # 组合启动各模块，选择场景与配置
├── navlab_description/   # 机器人几何、传感器安装位置和坐标系
├── navlab_interfaces/    # 自定义消息、服务和动作
├── navlab_localization/  # 位姿估计、传感器融合和动态坐标变换
├── navlab_mapping/       # 占据栅格、三维体素和高程地图
├── navlab_navigation/    # 路径规划、局部避障和速度控制
├── navlab_perception/    # 点云滤波、地面分割和障碍物提取
└── navlab_simulation/    # Gazebo 场景、模拟传感器和 ROS 2 桥接
```

### 计划中的数据流

1. 仿真加载机器人模型，发布点云、IMU 数据和真值位姿。
2. 感知模块提取地面和障碍物。建图模块根据位姿对齐多帧观测，更新栅格地图。
3. 导航模块结合目标、地图、当前位姿和局部障碍物生成 `/cmd_vel`，驱动仿真平台运动。

初期使用仿真真值。接入定位算法后，用估计位姿驱动建图与导航，保留真值用于误差评估。

## 数据管理

宿主机的 `~/Datasets` 只读挂载到 `/datasets`。新录制的数据放在 `/workspace/bags/`，生成的地图放在 `/workspace/maps/`，临时点云放在 `/workspace/data/`。这些目录由 Git 忽略。需要随项目分发的小型测试数据可放到对应软件包的 `test/data/`。
