# third_party

这里存放 NavLab 使用的上游算法和驱动源码。各上游仓库独立维护，主工程通过 [vcstool 版本清单](third_party.repos)固定源码版本。算法适配由 NavLab 模块负责，保留上游的工程结构。

`COLCON_IGNORE` 将第三方源码排除在工作区的自动包发现之外。NavLab 在定位包中直接编译需要的算法核心。

## 恢复源码

在新工作区根目录执行以下命令，恢复固定版本并初始化前端依赖。

```bash
vcs import src/third_party < src/third_party/third_party.repos
git -C src/third_party/FAST_LIO_ROS2 submodule update --init --recursive
```

## 依赖来源

| 目录 | 用途及接入条件 |
| --- | --- |
| FAST_LIO_ROS2 | [Ericsii 的 ROS 2 移植](https://github.com/Ericsii/FAST_LIO_ROS2/tree/ros2)，使用 ros2 分支的 fast_lio 作为唯一 FAST-LIO2 前端，依赖 ikd-Tree 子模块。 |
| point_lio_ros2 | dfloreaa 的 Point-LIO ROS 2 移植。仿真适配器直接编译估计器和 ikd-Tree，复用上游局部地图操作。 |
| direct_lidar_inertial_odometry | DLIO 官方 feature/ros2 分支，上游环境为 Humble。定位包在 Jazzy 下编译 Nano-GICP 和同步里程计核心。 |
| kiss-icp | 纯激光里程计，ros/ 提供 ROS 2 包，Python 模块提供 MCAP 读取器。 |
| kiss-slam | 离线 Python 框架，通过 KISS-ICP 读取数据。单独安装 Python 依赖，不作为 ROS 2 节点编译。 |
| glim、glim_ros2 | GLIM 核心库与 ROS 2 接口，上游列出 Jazzy 安装方式。 |
| livox_ros_driver2 | 原生硬件入口所需的 Livox 消息及驱动。NavLab 仿真快照适配器不依赖该驱动。上游 build.sh 支持 jazzy，需按 ROS 2 流程准备 package.xml。 |

清单不包含系统依赖。源码可用、Jazzy 编译通过和实际数据兼容需分别确认。只使用[仿真模块](../navlab_simulation/README.md)时可单独构建该包。
