# navlab_localization

本目录负责接入里程计算法，统一位姿和点云输出，并在已有地图上提供全局初始化与持续定位。当前提供 KISS-ICP、FAST-LIO2、Point-LIO、DLIO 和可选的 GLIM GPU 适配器。

## 先验地图定位

[完整接口定义表](../../docs/localization_interfaces.md) · [构建与运行](../../docs/localization_interfaces.md#6-构建与运行) · [全局初始化验证](../../docs/reports/bbs_initialization/README.md) · [选型对照](../../docs/reports/bbs_initialization/comparison/README.md) · [第一轮报告](../../docs/reports/localization_03/README.md)

[ROS 2 节点](scripts/localization_node.py)与[离线回放](benchmark/run.py)通过[同一套适配器](navlab_localization/registration.py)调用 GICP、VGICP 和 NDT-OMP。默认由 [3D-BBS](navlab_localization/bbs.py) 用单帧点云和里程计横滚、俯仰搜索整张地图，显式传入 `initial_map_odom` 则跳过全局搜索。用前端的同戳里程计和机体系扫描持续匹配三维地图，输出地图系位姿、定位诊断及可选的 `map → odom`。初始化失败只报告诊断，后续重试。首次成功后释放搜索索引。跟踪丢失后自动寻回仍在规划中。

从根菜单「5. 先验地图定位」或 `./navlab.sh localize --help` 进入。配准被拒绝时，保留上次修正量供下一次尝试，暂停发布位姿和 TF。新观测再次匹配成功后恢复。偏差超出局部匹配范围时需重启以重新搜索或提供初值。若已有其他模块发布 `map → odom`，设置 `publish_tf:=false`。

## 局部里程计

前端使用雷达点云，按算法需要融合 IMU。接入层处理传感器消息格式、时间单位和安装外参。当前仿真点云未提供逐点时间，扫描线编号不能代替采样时间。应注明实际采用的运动补偿方式。

| 统一输出 | 数据含义 |
| --- | --- |
| `/lio/odom` | `Odometry`，记录机体 `base_link` 在 `odom` 下的连续位姿 |
| `/lio/cloud_body` | `PointCloud2`，在 `base_link` 下表达的单帧点云 |

位姿和点云使用同一时间基准，发布频率可以不同。下游按点云参考时刻匹配位姿。实时运行时，里程计负责发布 `odom → base_link`。

[建图模块](../navlab_mapping/README.md)可直接使用前端输出。需要独立回放时再录制位姿、机体点云及相应时钟，同时保留配置、外参和时间约定。

## 前端接入

[注册表](navlab_localization/frontends.py)统一维护前端名称、动态库符号前缀、IMU 需求和默认体素边长。根脚本与菜单在加载 ROS 前直接读取源码，launch 和节点读取已安装的同一模块。修改后用 `NAVLAB_REBUILD=1` 重新构建。

复用 [LioAdapter](navlab_localization/lio.py) 的前端在 `src/` 实现以库前缀命名的 `_init`、`_scan` 和 `_error` 接口，在 CMake 安装 `libnavlab_<前缀>.so`，并提供 `config/<前端名>.yaml`。每个前端独立进程运行，初始化帧只发确认。新增适配器需覆盖离线和实时回放测试。

### DLIO

[编译脚本](cmake/dlio_core.py)从固定版本源码提取 IMU 积分、几何观测器、关键帧和子地图逻辑，修正上游空间度量循环的越界访问。[适配器](src/dlio.cpp)在点云时刻输出观测器位姿，使用同步子地图更新，耗时计入前端。Nano-GICP 最多使用 4 个 OpenMP 线程。

仿真假定水平起步、初始零偏为零、重力为 9.81 m/s²、雷达与 IMU 共址。跳过上游静止标定与逐点去畸变。收到跨越首个可用扫描时刻之前的 IMU 样本后建立首个关键帧，下一帧开始输出。剔除非有限点和机体中心各轴 ±1 m 盒内点，保留其余机体系点用于公共拼图。[配准体素](config/dlio.yaml)默认 0.25 m，与累计地图体素独立。

### GLIM GPU 里程计

[开发镜像](../../.devcontainer/Dockerfile)默认调用[安装脚本](../../.devcontainer/scripts/prepare_glim.sh)，校验固定版本的 GLIM 1.2.2、GTSAM、gtsam_points、METIS 和 CUDA 13.1 运行库，解包到镜像内的 `/opt/navlab/glim`。CMake 通过 `NAVLAB_GLIM_ROOT` 读取该目录，将适配器需要的动态库安装到包内。无需手动运行脚本，也无需设置全局库路径。

首次切换到新版环境时重建 Dev Container，在容器内用 `nvidia-smi` 确认驱动支持 CUDA 13.1，再从工作区根目录执行：

```bash
NAVLAB_REBUILD=1 ./navlab.sh glim source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=false
```

仅使用其他前端时可在构建镜像时传入 `--build-arg ENABLE_GLIM=0`。旧容器未设置 `NAVLAB_GLIM_ROOT` 时，CMake 仍可读取已有的 `build/glimdeps/root`。

[适配器](src/glim.cpp)使用二进制包配套的 LOOSE 初始化与 GPU VGICP 里程计。起步时保持静止至少一秒，等待初始状态估计完成。仿真使用同帧同步曝光、单位外参和固定体素预处理。输出扫描时刻的最新位姿，公共地图不追溯更新历史帧。未启动 GLIM 的子地图和全局优化模块。

## KISS-ICP 适配

[Python 接口](navlab_localization/kiss_icp.py)读取仿真 `PointCloud2` 中的 XYZ，通过[本地绑定](src/kiss.cpp)调用上游 KISS-ICP 核心库。每次处理返回同一时间戳的 `Odometry` 和机体点云。[独立里程计节点](scripts/frontend_node.py)订阅 `/lidar/points`，发布上述两个话题和估计 TF。输入来源与进程启停由 [navlab_bringup](../navlab_bringup/README.md) 管理。

此适配器仅面向当前单连杆仿真模型，约定 `base_link` 与 `lidar_link` 重合，输出 XYZ 点云，不使用 IMU 或逐点运动补偿。接入其他安装方式时需按实际外参转换位姿和点云。里程计提供位姿，速度与协方差未估计。

## FAST-LIO2 适配

[前端节点](scripts/frontend_node.py)将扫描与截至该时刻的 IMU 数据配对，[适配器](navlab_localization/lio.py)通过[本地绑定](src/fastlio.cpp)调用固定版本 Ericsii FAST_LIO_ROS2 的 IMU 积分、迭代滤波、点面匹配和 ikd-Tree。上游将算法和 ROS 节点写在同一源文件内，[构建脚本](cmake/fastlio_core.py)在构建目录提取所需部分，保留第三方源码原样。更新版本清单时需检查这些源码边界与合成测试。

当前只支持 Gazebo 的同步快照，雷达和 IMU 共用 `lidar_link`，安装外参为单位变换。IMU 加速度使用 m/s²，角速度使用 rad/s。每帧按消息头时刻进行 IMU 预测，跳过帧内反向去畸变。此路径不适用于真实 Livox 滚动扫描。前端内部体素见 [fastlio2.yaml](config/fastlio2.yaml)，与保存地图的体素独立。

起步时保持静止以初始化 IMU。建立时间基准、估计偏置和初始化局部地图期间，节点通过 `/lio/initializing` 发布原扫描的 `std_msgs/Header`，不填充虚假位姿。稳定输出沿用 `/lio/odom`、`/lio/cloud_body` 和 `odom → base_link`。

## Point-LIO 适配

[Point-LIO 绑定](src/pointlio.cpp)与 FAST-LIO2 共用 [IMU 同步和前端输出](scripts/frontend_node.py)以及 [Python 调用接口](navlab_localization/lio.py)。绑定使用上游 `point_lio_ros2` 的 30 维输出模型，把 IMU 作为观测逐次更新。局部匹配使用上游点面观测模型、ikd-Tree 和[局部地图操作](cmake/pointlio_map.py)。内部体素见 [pointlio.yaml](config/pointlio.yaml)。

当前配置面向雷达和 IMU 同位置、同朝向的 Gazebo 快照。起步时保持静止，首次同步的 IMU 数据用于确定重力方向，首个对齐的扫描用于建立局部地图。初始化帧只发 `/lio/initializing`。随后每个扫描发布一次位姿和点云。

同一扫描内的点共享消息头时间，每批最多 16 个降采样点，限制观测矩阵大小。批次之间不推进时间，不做帧内去畸变。仿真结果只衡量整帧输入下的表现，无法验证真实雷达的逐点时序和高频位姿输出。
