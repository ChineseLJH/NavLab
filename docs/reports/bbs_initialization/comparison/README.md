# 3D-BBS 与 Scan Context 的全局初始化对照

[报告索引](../../README.md) · [本组概览](../README.md)

**选型结论**　建图路线上，两组配对点改变航向后两种方法都能找到位置。离开路线后，Scan Context 在远距离组的 5 个静止起点都没有找对，其中 3 个返回了错误位姿。3D-BBS 在同组找对 4 个，另一个超时。因此 NavLab 默认接入 3D-BBS。Scan Context 只保留这份对照记录，不参与源码恢复、编译、菜单或运行。

## 来源与版本

| 组件 | 上游版本 | 本轮用法 |
| --- | --- | --- |
| Scan Context | [gisbi-kim/scancontext · 93672835](https://github.com/gisbi-kim/scancontext/tree/93672835bb85e9c03fedf0fbaf2d0491df12161e/cpp/module/Scancontext) | KAIST 与 Naver Labs 的 C++ 模块。[上游说明](https://github.com/gisbi-kim/scancontext/blob/93672835bb85e9c03fedf0fbaf2d0491df12161e/README.md#license)标注 CC BY-NC-SA 4.0。外部实验只在临时副本中移去未用的 ROS 1、OpenCV 和点云滤波头文件 |
| 3D-BBS | [KOKIAOKI/3d_bbs · 41529a34](https://github.com/KOKIAOKI/3d_bbs/tree/41529a34a2fb9618b5ff560fb3c2363f1615666d) | CPU 核心，全图平移与整周航向搜索，单候选 |
| GICP | [koide3/small_gicp · a8f2a42d](https://github.com/koide3/small_gicp/tree/a8f2a42d4e022d5afd0b815ee2e2acb7dd479519) | 两种方法复用 NavLab 的 [GICP 适配器](../../../../src/navlab_localization/src/registration/small_gicp.cpp)和同一份[配置](../../../../src/navlab_localization/config/registration.yaml) |

实验基线为 NavLab `076368d514237c887368042ccc87ff7475fd3ed5`，Intel Core Ultra 9 185H，ROS 2 Jazzy 容器。采用 BuildingFull 仿真，Point-LIO 处理 building_full_04 得到地图 building_full/v001。[地图哈希与建图归档路径](../replay.json)可用于核对输入。

- Scan Context 使用 20 环 × 60 扇区、80 m 半径、2 m 高度偏置。静态参考库包含扫描描述子及地图位姿，查询不排除最近帧。以环键检索 10 个近邻，按描述子距离排序，用扇区偏移恢复相对航向。外部适配器未应用原回环距离阈值。多候选实验对前 5 名串行精配准，在收敛者中选 GICP 误差代价除以内点数最小者。
- 3D-BBS 采用 0.35 m 体素、最高层编号 5、4 线程、18 m 查询半径、最多 768 个采样点。**对照实验时限 3 秒，最低得分设为 0**。[接入后单独复测](../README.md#接入后的冷启动)时限为 5 秒，另设得分和修正幅度门限。两次结果分别保存。
- 真值仅用于选取测试位置和事后评分。位置误差小于 0.5 m 且绝对航向误差小于 5° 计为通过。误接受表示精配准收敛但未达到上述标准。无解包括搜索超时和没有候选收敛。

## 重新仿真的六组起点

[计划点位](../plan.csv)包括 30 个三维位置、35 个起始位姿。A 与 B 共用位置，C 使用随机种子 20261227，其余分组使用 60217。距离按与起点高差小于 0.55 m 的建图轨迹采样点计算。使用 360° 雷达与静止 IMU 调平，未向算法提供位置和航向。

| 静止起点 | 数量 | Scan Context 通过 / 误接受 / 无解 | 3D-BBS 通过 / 误接受 / 无解 |
| --- | ---: | ---: | ---: |
| A 路线上，航向差 0～10° | 5 | 5 / 0 / 0 | 5 / 0 / 0 |
| B 同一位置，航向差 130～176° | 5 | 5 / 0 / 0 | 5 / 0 / 0 |
| C 随机位置和航向 | 10 | 1 / 6 / 3 | 7 / 0 / 3 |
| D 距路线 0.56～1.09 m | 5 | 4 / 1 / 0 | 5 / 0 / 0 |
| E 距路线 3.16～12.68 m | 5 | 0 / 3 / 2 | 4 / 0 / 1 |
| F 跨层同水平位置或近墙 | 5 | 2 / 2 / 1 | 4 / 0 / 1 |
| **合计** | **35** | **17 / 12 / 6** | **30 / 0 / 5** |

各起点保持航向平移约 0.8 m，另测终点单帧与沿途累积。每段尝试将 32 帧用局部 GICP 对齐到终点，合并后按 5 cm 体素抽稀，再做一次全局搜索。共 1,118/1,120 帧参与合并。[采集记录](profiles.csv)包含实际位移、帧数、局部对齐误差与计算耗时。

| 查询条件 | Scan Context 通过 / 误接受 / 无解 | 3D-BBS 通过 / 误接受 / 无解 | 两者耗时中位数，依次为 ms |
| --- | ---: | ---: | ---: |
| 起点单帧 | 17 / 12 / 6 | 30 / 0 / 5 | 202 / 1055 |
| 终点单帧 | 15 / 9 / 11 | 31 / 0 / 4 | 210 / 1205 |
| 沿途累积 | 16 / 5 / 14 | 30 / 0 / 5 | 514 / 1142 |

这一轮的 Scan Context 参考库每 10 帧保留 1 帧，共 276 帧，精配准前 5 名。耗时计入检索、精配准和超时，未计入建库、采集和局部合并。每种条件只运行一次。结果仅适用于本场景、参数和候选选择方式。

[210 次逐项结果](trials.csv)按 tag、method 和 view 唯一标识。sc 和 bbs 分别代表 Scan Context 和 3D-BBS，start、end、multi 分别代表起点、终点、累积。result 取 hit、wrong、none。anyhit 表示实际尝试的候选中是否至少一个通过真值评分。[分组统计](summary.csv)中的 median_hit_cm 只统计通过样本，p50_ms 和 p95_ms 统计全部尝试。

## 同路线回放对照

最早一次筛选用 building_full_03 的 Point-LIO 归档，路径见[回放记录](../replay.json)。在 32 个选定的同路线位置，Scan Context 全量 2,752 帧库仅精配准首选即通过 32/32，3D-BBS 通过 31/32，另一个超时。**这批位置和重新仿真的随机起点不同。** 另 8 次航向扰动复用了原扫描，不能增加独立样本数。

[首批汇总](route_summary.csv)中的 G0 为真值初值对照，sc、sc10、sc20 为全量、每 10 帧和每 20 帧保留一帧的参考库。top1 和 top5 是精配准前的命中次数，success 是首选候选精配准后的通过数，retry 单列了超时点复测。

其余 243 个时间点中，276 帧库从单候选的 239/243 提升至五候选的 243/243，138 帧库从 229/243 提升至 242/243。起始 4 帧与建图归档有完全重复的扫描，且同路线的相邻帧高度相关。详见[留出时间点明细](route_holdout.csv)。

原始点云和临时实验代码未纳入仓库。六组实验的外部归档 `scans.tar.gz` 的 SHA-256 为 `4c0534ab489a7003d77c9124b265bf6f92742e751bcd9dfd39af6fd3e2640046`。以上 CSV 足以复核计数和耗时分布，重新运行算法还需对应输入和上游源码。
