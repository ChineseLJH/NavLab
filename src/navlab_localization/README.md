# navlab_localization

本目录负责接入里程计算法，统一位姿和点云输出，并在已有地图上提供全局定位与重定位。当前提供 KISS-ICP 适配器，全局定位与重定位仍处于设计阶段。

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
