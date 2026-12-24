# navlab_localization

本目录负责接入里程计算法，统一位姿和点云输出，并在已有地图上提供全局定位与重定位。当前提供 KISS-ICP、FAST-LIO2 和 Point-LIO 适配器，全局定位与重定位仍处于设计阶段。

## 局部里程计

前端使用雷达点云，按算法需要融合 IMU。接入层处理传感器消息格式、时间单位和安装外参。当前仿真点云未提供逐点时间，扫描线编号不能代替采样时间。应注明实际采用的运动补偿方式。

| 统一输出 | 数据含义 |
| --- | --- |
| `/lio/odom` | `Odometry`，记录机体 `base_link` 在 `odom` 下的连续位姿 |
| `/lio/cloud_body` | `PointCloud2`，在 `base_link` 下表达的单帧点云 |

位姿和点云使用同一时间基准，发布频率可以不同。下游按点云参考时刻匹配位姿。实时运行时，里程计负责发布 `odom → base_link`。

[建图模块](../navlab_mapping/README.md)可直接使用前端输出。需要独立回放时再录制位姿、机体点云及相应时钟，同时保留配置、外参和时间约定。

## 全局定位与重定位

全局定位将实时观测与已有地图匹配，通过 `map → odom` 修正全局位置，保持局部运动估计连续。初始化或跟踪丢失时，通过重定位恢复全局参考并向导航模块报告定位状态。建图后端负责全局修正时，定位模块不重复发布同一变换。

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
