# third_party

这里存放 NavLab 使用的上游算法和驱动源码。各上游仓库独立维护，主工程通过 [vcstool 版本清单](third_party.repos)固定源码版本。算法适配由 NavLab 模块负责，保留上游的工程结构。

`COLCON_IGNORE` 将第三方源码排除在工作区的自动包发现之外。NavLab 在定位包中直接编译需要的算法核心。

独立的 [04 可通行性对照](../../docs/reports/traversability_04/README.md)使用[实验专用版本清单](../../experiments/traversability/sources.repos)。这些依赖只导入实验工作目录，不参与 ROS 工作区构建。

[室外和跨层闭环](../../docs/workflows.md#闭环导航实验)默认用 Jazzy 的 Nav2 Core、Constrained Smoother 与 MPPI Controller 二进制包。实测插件 1.3.14 和 pybind11-dev 2.11.1。开发镜像显式安装插件与 pybind11-dev，启动脚本用 CMake 独立构建实验适配器。无需向 vcstool 源码清单添加仓库。

[场景与算法致谢](../../README.zh-CN.md#致谢与来源)列出上游仓库。BuildingFull 使用的开源仿真地图来自 [Robot-Nav/Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup)，由[场景准备脚本](../navlab_simulation/scripts/prepare_scene.py)在数据集目录生成，独立于下方的 vcstool 源码导入。详见[原始场景文件、许可说明与安装](../../docs/recording.md#开源仿真地图来源)。

## 恢复源码

在新工作区根目录执行以下命令，恢复固定版本并初始化 FAST-LIO2 子模块。

```bash
vcs import src/third_party < src/third_party/third_party.repos
git -C src/third_party/FAST_LIO_ROS2 submodule update --init --recursive
```

## 依赖来源

| 目录 | 用途及接入条件 |
| --- | --- |
| FAST_LIO_ROS2 | [Ericsii 的 ROS 2 移植](https://github.com/Ericsii/FAST_LIO_ROS2/tree/ros2)，使用 ros2 分支的 fast_lio 作为唯一 FAST-LIO2 前端，依赖 ikd-Tree 子模块。 |
| point_lio_ros2 | dfloreaa 的 Point-LIO ROS 2 移植。仿真适配器直接编译估计器和 ikd-Tree，复用上游局部地图操作。 |
| 3d_bbs | [KOKIAOKI/3d_bbs](https://github.com/KOKIAOKI/3d_bbs) 的 CPU 核心负责全图初始化。直接编译 bbs3d.cpp 与 voxelmaps.cpp，使用 Eigen 和 OpenMP。随库安装 MIT 许可，未引入 CUDA 和上游 ROS 节点。Scan Context 仅作[外部实验对照](../../docs/reports/bbs_initialization/comparison/README.md)，不在依赖清单内。 |
| small_gicp | [koide3/small_gicp](https://github.com/koide3/small_gicp) 提供 GICP 和 VGICP。定位包编译 registration_helper.cpp，复用上游预处理、索引和 OpenMP 求解器。 |
| ndt_omp | [koide3/ndt_omp](https://github.com/koide3/ndt_omp) 提供 NDT-OMP。定位包直接实例化 PCL XYZ 模板，跳过上游 ROS 工程。两库共用[定位接口](../../docs/localization_interfaces.md)。 |
| direct_lidar_inertial_odometry | DLIO 官方 feature/ros2 分支，上游环境为 Humble。定位包在 Jazzy 下编译 Nano-GICP 和同步里程计核心。 |
| kiss-icp | 纯激光里程计，ros/ 提供 ROS 2 包，Python 模块提供 MCAP 读取器。 |
| kiss-slam | 离线 Python 框架，通过 KISS-ICP 读取数据。单独安装 Python 依赖，不作为 ROS 2 节点编译。 |
| glim、glim_ros2 | GLIM 核心库与 ROS 2 接口，上游列出 Jazzy 安装方式。 |
| livox_ros_driver2 | 原生硬件入口所需的 Livox 消息及驱动。NavLab 仿真快照适配器不依赖该驱动。上游 build.sh 支持 jazzy，需按 ROS 2 流程准备 package.xml。 |

## 地面分割实验依赖

[离线对比](../../docs/reports/ground_segmentation/README.md)复用开发镜像的 PCL，另在临时目录使用 pypatchworkpp 1.4.1 和 cloth-simulation-filter 1.1.7。[实验依赖清单](../../experiments/ground_segmentation/requirements.txt)固定轮子版本和摘要。无新增 vcstool 源码仓库或 ROS 运行时依赖。

[04 楼梯入口实验](../../docs/reports/terrain_04/approach/README.md)在临时目录独立编译 [staircase_autonomy](https://github.com/Prassi07/staircase_autonomy) 的独立检测核心与直线提取器。固定提交 `e403fbc6dc31a83c153a66d0c80457c5f5b25e1d`，BSD-3-Clause。仅用于离线对照，不随工作区构建或运行。

## 建图后端依赖

B5 的发布包探索与固定源码构建分开记录，详见[源码与依赖设计](../../docs/backend_design.md#b5-源码与依赖)。

下表列出[第二轮实验](../../docs/mapping_experiments.md#第二轮按需优化与完整系统对比)的主要依赖。五组均已固定源码版本，[当前可用命令](../../docs/backend_design.md#运行)按阶段单独构建。由于本目录有 `COLCON_IGNORE`，常规工作区构建会跳过这些仓库。

| 实验 | 上游目录 | 主要依赖与接入条件 |
| --- | --- | --- |
| B1 · GLIM Pose Graph | `glim`、`glim_ros2` | 复用 GLIM 子地图，需 GTSAM、gtsam_points 和 `libglobal_mapping_pose_graph.so`。 |
| B2 · GLIM Global Mapping GPU | 同 B1 | 使用 `libglobal_mapping.so`，需支持 CUDA 的 gtsam_points 和 VGICP GPU 因子。独立的 `glim_native` 适配器加载隔离镜像中的 GLIM 库与配套配置。 |
| B3 · RTAB-Map | [rtabmap](https://github.com/introlab/rtabmap)（master）、[rtabmap_ros](https://github.com/introlab/rtabmap_ros/tree/ros2)（ros2） | 核心库依赖 OpenCV、PCL。当前离线适配只构建核心库，ROS 2 包保留供扩展。当前核心为 0.25.5，`rtabmap_conversions` 要求 RTABMap 0.25.1 或更高兼容版本。 |
| B4 · HBA | [HBA](https://github.com/hku-mars/HBA)（main） | 上游使用 ROS 1 catkin、PCL、Eigen3、GTSAM。NavLab 在构建目录生成独立命令行版本，按文件交换点云和位姿。 |
| B5 · KISS-SLAM | `kiss-slam`、`kiss-icp` | 从两个固定提交构建本地 wheel，独立 Python 环境使用 MapClosures 2.0.2、Open3D 0.20.0。由上游 CMake 处理 g2o、SuiteSparse、Bonxai 等依赖。 |

清单不包含系统依赖。源码可用、Jazzy 编译通过和实际数据兼容需分别确认。只使用[仿真模块](../navlab_simulation/README.md)时可单独构建该包。
