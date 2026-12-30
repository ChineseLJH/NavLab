# 第一轮三维地图持续定位

[报告索引](../README.md) · [南线水平 0.70 m · 03、04 录包对照](../forward_lidar/README.md#南线历史录包)

用 `building_full_04` 的 Point-LIO 地图定位另一次录包 `building_full_03`。两次 Gazebo 录制起点和路线相同。各方法共享第一次回放生成的 2,745 个 Point-LIO 位姿，每隔 10 帧用一帧机体系点云配准，共 275 次。

**后续优先测 GICP，保留两阶段 ICP 作对照。** GICP 的位置 RMSE 比两阶段 ICP 低约 1.5 mm，单次更新中位耗时约为其 1/26，进程峰值内存约为其 1.9 倍。两阶段 ICP 的终点误差最小。当前 VGICP 配置在约 165–225 s 出现明显的位置偏差，单看算法返回的收敛标志会漏掉这种问题。

| 方案 | 位置 RMSE / cm | 位置 P95 / cm | 终点 / cm | 姿态 RMSE / ° | 接受更新 | 耗时 P50 / P95（ms） | 平均 CPU 时间 / ms | 峰值 RSS / MiB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| L0 Point-LIO | 6.77 | 11.53 | 6.65 | 0.370 | — | — | — | — |
| L1 两阶段 PCL ICP | 6.56 | 11.07 | 4.91 | 0.328 | 275/275 | 215.55 / 270.83 | 214.58 | 163 |
| L2 small_gicp GICP | 6.41 | 10.21 | 7.10 | 0.336 | 275/275 | 8.17 / 16.65 | 27.18 | 311 |
| L3 small_gicp VGICP | 11.91 | 22.65 | 5.75 | 0.416 | 269/275 | 6.32 / 13.92 | 21.71 | 310 |
| L4 NDT-OMP | 7.25 | 12.00 | 5.87 | 0.345 | 275/275 | 42.55 / 87.53 | 116.52 | 113 |

![位置误差与单次更新时间，下图纵轴为对数刻度](curves.png)

[完整数值和输入清单](results.json) · [离线入口](../../../src/navlab_localization/benchmark/run.py) · [当前定位接口](../../localization_interfaces.md)

## 旧项目的 ICP 来源

1. 旧库 `LIVOX-MID-360` 提交 `8ebc63d` 中的 `src/FASTLIO2_ROS2` 指向 [liangheming/FASTLIO2_ROS2 的 f516daa](https://github.com/liangheming/FASTLIO2_ROS2/tree/f516daac08bc46e50e814a2e7d6c8352ed8141bb)。之后拆入 `lidar_slam_modules` 的 `icp_localizer.cpp` 和头文件与该版本逐字节一致，`MID360_QUAD_SLAM` 中也相同。
2. [2024-06-04 的提交 d433da0](https://github.com/liangheming/FASTLIO2_ROS2/commit/d433da0635d1917f8179baa41f35fc31a007d341) 已包含相同的两阶段配准函数。[头文件](https://github.com/liangheming/FASTLIO2_ROS2/blob/f516daac08bc46e50e814a2e7d6c8352ed8141bb/localizer/src/localizers/icp_localizer.h#L37-L40) 创建两个标准 PCL ICP 对象。[实现](https://github.com/liangheming/FASTLIO2_ROS2/blob/f516daac08bc46e50e814a2e7d6c8352ed8141bb/localizer/src/localizers/icp_localizer.cpp#L68-L87) 串联粗配准和精配准。[节点](https://github.com/liangheming/FASTLIO2_ROS2/blob/f516daac08bc46e50e814a2e7d6c8352ed8141bb/localizer/src/localizer_node.cpp#L123-L163) 负责预测初值和更新全局变换。
3. 旧库本地构建的 `localizer_node` 链接 PCL 1.12 系列，符号中有 `IterativeClosestPoint<PointXYZI, PointXYZI, float>` 和 `TransformationEstimationSVD`。以 PCL 1.12.1 为例，[默认求解器](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.12.1/registration/include/pcl/registration/icp.h#L154-L162) 使用 SVD，[ICP 迭代](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.12.1/registration/include/pcl/registration/impl/icp.hpp#L174-L224) 求对应点并估计刚体变换。[适配分数](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.12.1/registration/include/pcl/registration/impl/registration.hpp#L135-L161) 是最近邻距离平方的均值，按米输入时单位为 m²。
4. [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION/blob/main/scripts/global_localization.py#L42-L50) 也有粗细两级思路，使用 Python 和 Open3D。没有找到两者直接继承代码的证据。算法背景可读 [Besl 与 McKay 1992 年的论文](https://doi.org/10.1109/34.121791)。

## 评测口径

- 地图 `building_full/v001` 有 2,509,225 个点，保存体素为 0.05 m。初始 `T_map_odom` 取单位阵。预测值为 `T_map_odom × T_odom_body`。接受配准时更新为 `T_map_body × inverse(T_odom_body)`，其他时刻保留上次变换，继续使用最新里程计。
- 只在评分端读取真值。取建图轨迹首帧和同一时刻的仿真真值确定固定的 `T_map_world`。查询轨迹按精确时间戳取真值，所有方法共用这一变换，未对每条轨迹单独拟合。位置统计使用全部 2,745 帧的三维欧氏误差，姿态误差取相对旋转角。
- L1 直接编译指定版本的定位器。粗配准体素 0.25 m、最多 5 次、分数上限 0.2 m²，精配准体素 0.10 m、最多 10 次、分数上限 0.1 m²。两级都需收敛。XYZ 地图由上游按 XYZI 读取，PCL 会提示缺少 intensity，默认匹配仅用 XYZ。
- L2、L3 使用 [small_gicp](https://github.com/koide3/small_gicp) 的 0.10 m 降采样和 10 邻域协方差，最大对应距离 1 m，最多 20 次迭代，VGICP 高斯体素 1 m。要求收敛且至少 3 个内点。L4 使用 [ndt_omp](https://github.com/koide3/ndt_omp)，0.10 m 降采样、1 m 网格、DIRECT7、步长 0.1、变换阈值 0.01、最多 30 次，检查收敛。全部方法拒绝非有限位姿。接受更新次数只反映各自门限。
- Intel Core Ultra 9 185H，容器 PCL 1.14.0，Release。各方法分进程顺序运行，L1 沿用上游默认实现，其余使用 4 线程。L1 每帧重新设置两级目标，其他方案复用地图索引。计时含扫描预处理和更新，排除读盘、首次准备地图和前端开销，CPU 时间为进程各线程之和，峰值内存包含建索引阶段。
- 离线更新立即应用于对应时间戳。未模拟计算延迟、跨楼层误匹配、真实雷达运动畸变和无初值启动。单次同路线回放不足以判定毫米级差距能否复现。下一轮应改变初始平移和航向，比较收敛时间和误接受率。

## 接入正式适配器后的复测

第一轮表格和曲线保留原始实验数据。两阶段 ICP 仅作为历史参照。当前构建和回放通过第三方版本清单接入 GICP、VGICP 和 NDT-OMP，详见[构建、复现与测试](../../localization_interfaces.md#6-构建与运行)。

同一份归档经过正式适配器复测，三条轨迹的位置 RMSE 分别为 6.41、11.91、7.25 cm，接受次数分别为 275、269、275，与原始实验一致。当前进程包含 Python 绑定和输入检查，耗时与峰值内存见[复测数据](adapters.json)。计时口径与原始 C++ 进程有差异。

## 根入口验收

使用上表同一版地图和查询归档，从第 5 项「已知初值定位 → 离线复测」运行三种方法。各 275 次更新的接受与拒绝记录和[适配器复测](adapters.json)完全一致，三条 2,745 帧轨迹与复测结果的逐分量差异均小于 1e-12。

另用 `building_full_03` 在 0.700 s 的第一帧做初值扰动检查。将初始 `T_map_odom` 的 x 增加 0.5 m，偏航增加 5°。以同一固定地图系真值评分，单帧修正后 GICP、VGICP、NDT-OMP 的位置误差分别为 0.34、0.74、2.79 cm，姿态角误差分别为 0.024°、0.048°、0.078°。

[ROS 2 接口测试](../../../src/navlab_localization/test/ros_smoke.py)使用相同扰动，验证错时不配对、位姿与 TF 一致、地图外样本拒绝和原地点云恢复后的再次接受。这里测试的是已知起点附近的一帧，不能推断任意位置启动的成功率。
