# NavLab 模块输入输出总表

[文档首页](README.md) · [系统架构](architecture.md) · [定位详细接口](localization_interfaces.md) · [离线后端](backend_design.md) · [更新清单](#更新清单)

**先看你要完成的任务。** 同一个里程计前端可以把输出交给建图记录器，也可以交给先验地图定位器。建图产生地图，定位加载一版已有地图。两者可以共用前端，不要求定位时再建一次图。

| 任务 | 启动前需要什么 | 运行时持续输入 | 最终得到什么 |
| --- | --- | --- | --- |
| A 采集 | Gazebo 场景、载体、采集航点或人工控制 | 运动指令、仿真时间 | 传感器观测和可复用的 MCAP 录包 |
| B 离线建图 | 录包、前端选择、可选的后端与精化配置 | 按时间读取点云，惯性前端还要 IMU | 轨迹、累计点云；选定阶段导出为独立三维地图版本 |
| C 先验地图定位 | 已导出地图，可选初始 `map → odom` 和配准方法 | 同戳的里程计位姿和机体系单帧点云 | 地图系机体位姿、定位诊断、可选的全局修正 TF |
| [地面分割](#地面分割离线实验)和[地形分析](#离线地形分析) | 完整地图、对应的地面标签或标签生成所需的索引 | 离线读文件 | 逐点标签、多层地形和楼梯候选 |
| [单层规划实验](#c4-单层静态规划实验) | 04 地图、起点和目标，可选 03 定位归档 | 实验栅格和规划请求 | 路径与评估结果，无控制命令 |
| 独立评估 | 估计结果、参考轨迹或参考地图、运行记录 | 可直接读取文件 | 误差、地图质量、性能统计和图表 |

```mermaid
flowchart LR
  sim["仿真与采集"] -->|录制| bag[("MCAP")]
  demo["快速开始 · 合成录包"] --> bag
  sim -->|实时| frontend["里程计前端"]
  bag -->|回放| frontend
  frontend -->|"位姿 + 机体系单帧点云"| record["建图记录器"]
  record -->|归档| rtabmap["RTAB-Map 可选"]
  bag -->|原生流程| native["GLIM / KISS-SLAM"]
  record -->|基础拼图| export["地图导出"]
  rtabmap --> export
  native --> export
  record -->|LIO 归档| refine["HBA 可选"]
  rtabmap --> refine
  native --> refine
  refine --> export
  export --> maps[("三维地图版本")]
  maps -->|完整 XYZ| terrain["navlab_perception 离线地形分析"]
  maps --> ground["地面标签归档"]
  ground -->|同序掩码| terrain
  maps -->|启动时加载| loc["持续定位"]
  maps --> search["3D-BBS 全图初始化"]
  frontend -->|重力方向与单帧| search
  search -->|候选位姿| loc
  init["可选初始全局修正"] --> loc
  frontend -->|"同戳位姿 + 单帧点云"| loc
  loc --> out["全局位姿、TF、诊断"]
```

## A 采集和回放

| 模块 | 输入来自哪里 | 必需输入与可选项 | 输出 | 交给谁 |
| --- | --- | --- | --- | --- |
| [启动与编排](../navlab.sh) · navlab_bringup | 用户、运行配置 | 场景或录包、运行模式、前端。可选后端、精化、采样间隔、`NAVLAB_DOMAIN_ID` | 启动参数、运行目录、日志，ROS 域默认 168 | 仿真、回放、建图、评估。第 5 项可独立启动在线定位节点或离线复测。容器不可用或构建失败时中止对应命令 |
| [仿真桥接](../src/navlab_simulation/config/bridge.yaml) · navlab_simulation | Gazebo 场景、传感器模型 | 场景与安装参数，运动时接收 `/cmd_vel` | `/lidar/points` PointCloud2、`/lidar/imu` Imu、`/clock` Clock、`/ground_truth/odom` Odometry 和仿真 TF | 前端、采集脚本、录包、独立评估 |
| [采集巡航](../src/navlab_simulation/scripts/follow_waypoints.py) | 航点配置、仿真桥 | 航点、`/ground_truth/odom` | `/cmd_vel` Twist | 仿真运动插件。该脚本依赖真值，仅用于采集 |
| [录包](../src/navlab_bringup/scripts/run_simulation.sh) | ROS 2 总线 | 未占用的包名，订阅上述传感器、时钟、真值、`/tf`、控制指令 | `bags/<名称>/` 下的 MCAP 与元数据 | 回放、原生建图、录包检查。包名无效或已占用时退出 |
| [快速开始样例](../src/navlab_bringup/scripts/synthetic_bags.py) | 内置三平面场景和两段平移轨迹 | 容器中的 ROS 2 Python 环境和新名称前缀，无可选参数 | `bags/<前缀>_{map,query}/`，各含 16 帧点云、IMU、时钟和真值 | 录包检查、建图与离线定位复测。前缀无效或任一目录已存在时拒绝写入。写盘中断可能留下部分数据 |
| [读包节点](../src/navlab_bringup/scripts/bag_source.py) | 录包、建图记录器 | 点云，按需读取 IMU，接收 `/mapping/paired` 确认 | 传感器话题与 `/clock`，结束时调用 `/mapping/finish`。有真值时提取 `ground_truth.tum` | 前端、记录器、评估。原录包的控制指令和仿真 TF 不送入估计器 |

## B 里程计、拼图和地图交付

**前端的共同输出**是 `/lio/odom`（Odometry，`odom → base_link`）、`/lio/cloud_body`（PointCloud2，`base_link` 下的单帧 XYZ）和 `/tf` 中的 `odom → base_link`。位姿和扫描同戳。初始化未得到有效估计时只发 `/lio/initializing`（Header）。当前仿真假定 `lidar_link` 与 `base_link` 重合。

| [前端](../src/navlab_localization/navlab_localization/frontends.py) | 单帧 `/lidar/points` | `/lidar/imu` | 可直接交给谁 | 可选离线优化路线 |
| --- | --- | --- | --- | --- |
| KISS-ICP `kiss_icp` | 必需 | 不用 | 建图记录器、持续定位器 | KISS-SLAM `kiss_slam` 从录包运行原生流程 |
| FAST-LIO2 `fastlio2` | 必需 | 必需 | 建图记录器、持续定位器 | RTAB-Map、HBA 或两者顺序运行 |
| Point-LIO `pointlio` | 必需 | 必需 | 建图记录器、持续定位器 | 同 FAST-LIO2 |
| DLIO `dlio` | 必需 | 必需 | 建图记录器、持续定位器 | 同 FAST-LIO2 |
| GLIM `glim` | 必需 | 必需 | 建图记录器、持续定位器 | GLIM 原生全局优化从录包运行，需要 GPU 环境 |

以上是接口兼容关系。已有的定位整包复测使用 Point-LIO。[前端节点](../src/navlab_localization/scripts/frontend_node.py)负责将 IMU 对齐到扫描时刻，定位器无需再订阅 IMU。

| 模块 | 输入来自哪里 | 实际需要什么 | 输出 | 交给谁 |
| --- | --- | --- | --- | --- |
| [建图记录器](../src/navlab_mapping/scripts/map_recorder.py) | 前端 | 同戳位姿和机体系点云、初始化通知 `/lio/initializing`、地图体素与归档间隔 | `frontend.tum`、`map.pcd`、`run.json`、可选 `clouds/<ns>.pcd`，预览 `/mapping/preview` | 地图导出、离线优化、回放评估、RViz |
| 读包确认与结束 | 记录器和读包节点 | 已完成配对或初始化的帧头、结束请求 | `/mapping/paired` Header、`/mapping/finish` Trigger 响应 | 读包节点做流量控制并确认写盘，仅录包回放路径使用 |
| 基础拼图 `none` | 建图记录器 | 前端位姿和扫描 | `odom` 系累计点云及前端轨迹 | 可直接导出，保留逐帧归档后也可重做优化 |
| [RTAB-Map](../src/navlab_mapping/native/rtab.cpp) `rtabmap` | 三种 LIO 的归档 | 位姿、同时间戳的机体系扫描和后端参数 | `rtab.tum`、`closures.csv`、数据库 | HBA 或地图重建 |
| [GLIM 原生优化](../src/navlab_mapping/navlab_mapping/glim_native.py) | MCAP | 点云、IMU、GLIM 配置 | `glim/traj_lidar.txt` | 与原始扫描按时间配对后交给 HBA 或地图重建 |
| [KISS-SLAM](../src/navlab_mapping/navlab_mapping/kiss_native.py) | MCAP | 点云、KISS-SLAM 配置 | `before.tum`、`coarse.tum`、`after.tum` | 最终轨迹与原始扫描配对，交给 HBA 或地图重建 |
| [HBA 精化](../src/navlab_mapping/navlab_mapping/offline.py) `hba` | LIO 归档或上一步优化结果 | 选定轨迹与逐帧扫描，当前两层配置至少 55 对 | `hba.tum` | 地图重建 |
| [离线地图重建](../src/navlab_mapping/navlab_mapping/offline.py) | 优化阶段 | 同一批扫描、初始与最终位姿、体素边长 | `optimized.tum`、`baseline.pcd`、`map.pcd`、`run.json` | 地图评估、预览、导出 |
| [地图导出与校验](../src/navlab_mapping/navlab_mapping/catalog.py) | 用户选定的实验阶段 | 地图名、阶段清单、累计地图和对应轨迹 | `maps/<名称>/vNNN/`，含 `map.pcd`、`run.json`、`frontend.tum` 或 `optimized.tum` | 持续定位器、版本管理、地图预览 |

**两类 PCD 要分清。** `clouds/<ns>.pcd` 是当时机体看到的单帧点云，`map.pcd` 是拼接后的整张地图。在线定位需要保留完整的地图版本目录，包括整图、轨迹和 `run.json`，无需原实验目录。重做 RTAB-Map、HBA 或离线定位回放还需要对应的逐帧观测。

## C 先验地图定位

使用 `./navlab.sh localize --ros-args` 指定地图，可选初始修正量，在线订阅现有前端。使用 `./navlab.sh localize --replay` 读取独立归档。单独运行 `./navlab.sh localize` 显示帮助。[定位节点](../src/navlab_localization/scripts/localization_node.py)负责 ROS 消息，[Localizer 和 Registration](../src/navlab_localization/navlab_localization/registration.py)负责位姿更新与配准。算法门限、消息类型和异常码见[定位详细接口](localization_interfaces.md)。

在线启动必填 `map_id`，可选 `initial_map_odom`、`bbs_config`、`method`、`config`、`update_hz`、`publish_tf`。地图校验、目标索引构建或初值检查失败时终止启动。运行中遇到无效位姿、坐标系错误或时间戳回退时发布错误诊断，暂停位姿和 TF，直到再次配准成功。

| 模块 | 谁给它数据 | 它需要什么 | 它输出什么 | 谁使用输出 |
| --- | --- | --- | --- | --- |
| 地图加载与校验 | 地图库 | `map_id`、地图版本目录 | 校验过的 `map` 系 XYZ、实际版本号 | 配准器、诊断 |
| 目标地图预处理 | 地图加载器、算法配置 | 地图点云、方法、体素和方法参数 | GICP（`gicp`）的 KD 树和协方差点云、VGICP（`vgicp`）的高斯体素地图，或 NDT（`ndt`）网格。启动时建立一次 | 所选方法每次配准复用 |
| [3D-BBS](../src/navlab_localization/navlab_localization/bbs.py)（`3d_bbs`） | 地图库、同步器 | 默认读取地图 XYZ、机体系扫描、同戳里程计的横滚与俯仰，可选 `bbs_config` | 地图系机体候选、得分、耗时。搜索超时、无解或精配准被拒时保持未初始化，不发位姿和 TF | 首次精配准、诊断，下一次更新重试 |
| 手动初始修正 | 可选启动参数，提供时跳过搜索 | `initial_map_odom`，平移 xyz 和四元数 xyzw | 初始 `T_map_odom` | 位姿预测器 |
| 时间同步 | 里程计前端 | 同戳 `/lio/odom` 和 `/lio/cloud_body` | 时间戳、`T_odom_body`、机体系扫描 | 预测器与配准器。未配对不触发 |
| 位姿预测 | 当前里程计和修正量 | `T_odom_body`、最近一次有效的 `T_map_odom` 或初值 | `T_map_body_guess = T_map_odom × T_odom_body` | 配准初值、两次更新间的位姿推算 |
| 扫描配准 | 同步器、预测器、目标地图索引 | 一帧机体系 XYZ、预测位姿、已准备的目标索引 | `Match`，含状态、成功时的 `T_map_body`、迭代数、可用的内点数与得分、耗时 | 修正量更新、状态发布、离线统计 |
| 修正量更新 | 配准器、同步器 | 接受的 `T_map_body` 和**同一时刻**的 `T_odom_body` | `T_map_odom = T_map_body × inverse(T_odom_body)`，拒绝时保持原值 | 下一帧预测、TF 发布 |
| 在线发布 | 定位器 | 当前修正量、里程计、配准状态 | `/localization/pose`（地图系机体位姿）、可选 `/tf`（`map → odom`）、`/localization/status` | 可视化、诊断，后续供导航使用。拒绝后暂停位姿和 TF，恢复成功后继续 |
| [离线回放](../src/navlab_localization/benchmark/run.py) | 地图库、独立前端归档 | 地图、查询归档、全新输出路径，评分端另读建图和查询真值。可选 `--init`、`--bbs-config`、方法、采样间隔和配置 | 首次得到修正量后的全频轨迹、每次尝试的计时与诊断日志、`results.json` | 评估与方法对比。全程初始化失败时保留诊断、耗时和 uninitialized 摘要，不生成修正轨迹。已有修正时若配准被拒，则保留旧修正并记录状态。输入校验或算法进程失败时中止，可能留下部分文件 |

### 一帧数据走完定位链路

以下展示显式单位初值的历史样例。默认自动模式先执行 3D-BBS 搜索，流程见[全局初始化验证](reports/bbs_initialization/README.md)。

取 [Point-LIO 复测](reports/localization_03/adapters.json)中 `building_full_03` 的 0.700 s，先验地图是用另一次录包生成的 `building_full/v001`。下面仅展示平移，实际计算包含旋转。

| 经过的模块 | 这一帧交出去的数据 |
| --- | --- |
| Point-LIO 归档 | 20,201 个机体系 XYZ 点和 `odom` 系位置 (4.10, −0.98, 0.19) mm |
| 预测器 | 初始修正为单位变换，预测地图系位置仍为 (4.10, −0.98, 0.19) mm |
| GICP | 与已加载的目标地图配准，2 次迭代，9,893 个内点，接受地图系位置 (0.79, −1.00, 0.05) mm |
| Localizer | 更新 `map → odom` 的平移为 (−3.32, −0.02, −0.14) mm，留给下一帧预测使用 |

## 显示和评估

| 模块 | 输入 | 输出 | 使用方 |
| --- | --- | --- | --- |
| [轨迹显示](../src/navlab_evaluation/scripts/trajectory_view.py) | `/lio/odom`、可选 `/ground_truth/odom` | `/lio/path`、`/ground_truth/path` | RViz |
| [地图预览](../src/navlab_mapping/scripts/saved_map.py) | 保存的 `map.pcd`、可选轨迹 | 命名空间下的 `map` 点云与 `path` 路径 | RViz |
| [轨迹评估](../src/navlab_evaluation/scripts/evaluate_trajectory.py) | 估计轨迹、独立真值 | `evaluation.json`、`trajectory.png` | 开发者 |
| [性能汇总](../src/navlab_evaluation/navlab_evaluation/performance.py) | 读包、前端和拼图各阶段的计时记录 | `timing.csv`、`performance.json` | 运行性能分析 |
| [批量评估](../src/navlab_bringup/scripts/benchmark.py) | 完整批次的五条路线结果、共同时间戳、参考轨迹与点云。可选原生后端统计 | [对比报告](../src/navlab_evaluation/README.md#五条路线的批量评估)、误差与地图指标、`curves.png`、`map_2f.png`、`map_4f.png`、`map_side_view.png` | 算法选型与回归验证。批次不完整或时间戳校验失败时中止，已创建的报告目录可能保留部分文件 |

仿真真值用于采集巡航、可视化和独立评估。前端、后端求解器和在线定位器都不依赖真值。

## 地面分割离线实验

[输入、版本、指标和复现](reports/ground_segmentation/README.md)。[分割接口](../src/navlab_perception/README.md#地面分割接口)保留完整 XYZ。整图和逐帧回放的同序标签供离线地形分析读取，不发布 ROS 话题。规划中的在线环境感知仍未接通。

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [地面分割](../experiments/ground_segmentation/methods.py) | 单帧组取 03 的机体系 XYZ 按同戳 Point-LIO 姿态旋转至 odom 轴向，原点为传感器。整图组取 04 地图的室外部分。单位 m | 按组固定高度法、PCL 及 Patchwork++ 或 CSF，无运行时切换 | 每点一个布尔值，顺序与输入一致。只送评估器，原点云完整保留 | 无候选记录为空帧。输出越界、重复、形状或类型异常、中途修改输入均终止 |
| [实验与评分](../experiments/ground_segmentation/run.py) | 03 前端归档、同戳仿真真值、04 正式地图、PCL 适配库、全新输出目录。真值仅用于评分 | 无 | 逐帧 scans.csv、汇总 summary.json，供报告复核 | 缺帧、缺同戳位姿、地图校验失败、目录已存在时中止，可能留有部分文件。无参考点的比例记 null |
| [完整 PCD 分割](../experiments/ground_segmentation/full_map.py) | 04 正式地图版本，map 系 XYZ，单位 m | `--sources` 使用同版轨迹与帧索引过滤头顶回波，`--library` 加入 PCL 和 CSF，`--reference` 仅评分 | [离线复核](reports/ground_segmentation/full_map/README.md)读取 ground.pcd、remaining.pcd、masks.npz 和 summary.json。未选中不等于障碍 | 版本、索引、掩码或写盘复核异常时中止，已有输出目录不覆写 |
| [原始帧索引与评分参考](../experiments/ground_segmentation/map_reference.py) | 04 原包、同版地图、前端轨迹及同戳仿真真值 | 已有索引可跳过回放 | sources.npz 给分割器，真值仅用于独立参考掩码 | 缺帧、坐标或顺序不一致时停止 |
| [04 逐帧分割与拼图对比](reports/ground_segmentation/replay_04/README.md) | 04 录包、同戳 Point-LIO 轨迹与原始地图、PCL 适配库、全新目录。调平 XYZ 以雷达为原点，单位 m | `--reference` 仅用于回放结束后评分 | 对比 PCL、Patchwork++、CSF。输出 timing.csv、masks.npz（按地图点顺序）、summary.json，供离线评估与绘图 | 时戳或代表点不符、回放不完整、参考图不符时停止。已有目录不覆写 |
| [04 近场覆盖复核](reports/ground_segmentation/near_field_04/README.md) | 原始 04 录包、地图元数据、同戳前端姿态、评分用仿真位姿、PCL 适配库、新输出路径 | 无 | 各水平距离段的观测数和地面候选数，JSON 供离线复核 | 缺帧、位姿或地图不符时停止，不覆盖文件。无样本不判定 |
| [04 地形剖面实验](reports/terrain_04/README.md) | 04 完整 map 系 XYZ（m）、逐帧 PCL 与整图分割掩码、对应摘要，取预设剖面 | 无 | 高度峰、相邻高差、起始位置间距（m），标准输出 JSON 仅供离线对照 | 输入缺失或摘要不符时停止。峰不足两处时差值列表为空，不输出通行结论 |

## 离线地形分析

[运行方式与字段](../src/navlab_perception/README.md) · [04 自动搜索结果](reports/terrain_04/automatic/README.md)。colcon 安装 `navlab_perception` 后，由 `python3 -m navlab_perception.analyze` 读取[独立实验](../experiments/README.md)生成的标签。当前仅通过文件交接。在线感知、可通行性判定与代价地图接入仍在规划中。

| 模块 | 来源与必需输入 | 可选输入 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [地面标签读取](../src/navlab_perception/navlab_perception/ground.py) | 三维定位地图版本、分割目录的 summary.json 与 masks.npz，同一地图和轨迹 | 默认 `view` 局部水平面加观测高度，可选 `pcl` 逐帧 RANSAC 入图标签。兼容旧实验 | 完整 map 系 XYZ（m）、同序布尔标签与来源摘要，给地形计算 | 地图、类型、点数、方法或摘要不符时拒绝读取。整图单平面不能替代逐帧结果 |
| [多层地形分析](../src/navlab_perception/navlab_perception/analyze.py) | 完整 XYZ、逐点地面标签及新目录 | 无需真值、楼层高度或楼梯位置 | `navlab.terrain.v1` 的 terrain.npz、summary.json，含高程、坡度（度）、粗糙度和高差（m）、楼梯候选，供离线复核 | 输入无效、写入失败时中止，不覆盖已有目录。无观测保留未知，无法拟合记 NaN，未检出返回空列表 |
| [04 地形复核](../experiments/terrain/review.py) | 04 地图、两种地形输出、仅用于评分的同版仿真参考掩码、新目录 | 无 | scores.json、stairs.png 供开发者复核 | 版本、起始点序或高度对不上时停止，不回写地图或地形 |
| [04 楼梯入口对照](reports/terrain_04/approach/README.md) | 04 原始录包、同戳估计轨迹、地图、开源测试库、仅用于评分的仿真位姿、新目录 | 可选绘制逐帧图 | 输入摘要和逐帧上行候选，汇总提前量与检测耗时供离线复核 | 地图不符、缺帧、窗口不完整或无有效越线时停止。未连续命中不报告提前量 |

## C4 单层静态规划实验

[独立实验与复现](reports/navigation_04/README.md)在隔离 ROS 域运行，只产出评估数据。没有接入 `navlab.sh`、正式地图导出或运动控制。

| 模块 | 输入来自哪里 | 必需输入与可选项 | 输出 | 下游与失败行为 |
| --- | --- | --- | --- | --- |
| [平地投影](../experiments/navigation/grid.py) | 04 的 Point-LIO 地图库 | 完整 `building_full/v001`、固定参考高度和网格范围 | `ground.pgm`、`ground.yaml`、`grid.json` | 供 map_server 加载。地图校验失败、越界或输出目录已存在时停止，无地面证据且无障碍的格子保留未知 |
| [路径请求](../experiments/navigation/run.py) | map_server、实验用例，可选 03 定位归档 | `/map`、地图系起终点、[规划配置](../experiments/navigation/planner.yaml)。可选 `--replay` 额外读取同地图的 GICP 已接受位姿 | `/compute_path_to_pose` 返回路径或错误，保存 `paths.json` 和成功路径的 XY CSV | 仅供离线复核与制图。无效归档、地图不一致、超时或断言不符时实验失败，障碍和未知目标预期无路径 |
| [拱门复核](../experiments/navigation/arches.py) | 04 点云与入口路径 | 同版地图、栅格摘要、半径、入口路径 | `arches.json`、`arches.png` | 仅评估三处截面。缺少地面、顶部证据或未按预期穿过时停止，不反馈给规划器 |

## 规划中的模块

以下只约定数据需求，话题名、消息类型和频率尚未定稿。

| 模块 | 预期输入 | 预期输出 | 下游 |
| --- | --- | --- | --- |
| 机器人描述 navlab_description | 机器人几何、传感器安装标定 | 机体到各传感器的静态外参、碰撞几何 | 输入适配、感知、规划 |
| 环境感知 navlab_perception | 机体系扫描、外参、运动估计 | 地面、障碍物、地形观测 | 滚动局部地图、避障 |
| 滚动局部地图 navlab_mapping | 连续位姿、局部环境观测 | 机器人附近的可通行区域与障碍信息 | 局部规划 |
| 分层导航地图 navlab_mapping | 版本化三维地图、楼层范围、通行条件 | 楼层栅格、地图原点与分辨率、跨层连接 | 全局规划 |
| 跟踪丢失检测与自动寻回 navlab_localization | 先验地图、当前扫描或短时子图 | 经过验证的初始地图系位姿或失败状态 | 持续定位 |
| 全局规划 navlab_navigation | 全局位姿、目标、导航地图 | 全局路径或规划失败 | 局部规划与跟踪 |
| 局部规划与控制 navlab_navigation | 路径或相对目标、里程计、局部障碍信息 | 速度指令、到达或受阻状态 | 仿真平台或实机控制器 |

[navlab_interfaces](../src/navlab_interfaces/README.md)负责共享消息定义，[third_party](../src/third_party/README.md)提供固定版本的上游源码。它们提供开发依赖，不单独发布运行时数据。

## 开发验证

| 工具 | 入口 | 必需和可选输入 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [工作区测试](../src/navlab_bringup/scripts/test_workspace.sh) | `./navlab.sh test` | Jazzy 容器、工程与已恢复的上游源码。无需录包、地图或可选实验轮子 | 增量构建结果和各组单元测试输出，供开发者检查 | 构建、加载安装包或任一组测试失败时以非零状态退出。不会启动导航或仿真 |

## 更新清单

改动接口时在同一变更中更新受影响的行，同时核对生产者和消费者。只改内部实现且输入、输出和行为均未变化时，不需要重写接口表。

| 什么时候改 | 同步更新什么 | 重点核对 |
| --- | --- | --- |
| 新增、拆分、移除模块，或规划功能接通 | 本表、[系统架构](architecture.md)、[项目首页](../README.md)的进度 | 上下游、运行入口、已实现与规划边界 |
| 改话题、服务、TF、时间戳、数据格式或失败行为 | 本表、相关模块 README、[定位接口](localization_interfaces.md)中受影响的部分 | 发布与订阅双方、类型、单位、坐标系、QoS、超时与降级 |
| 增减算法、数据源、参数、默认值或兼容组合 | 前端注册表、对应配置和接口文档、[启动说明](../src/navlab_bringup/README.md)或[后端设计](backend_design.md) | 哪些输入必需、可选、互斥，默认行为是否改变 |
| 改根脚本菜单、命令参数或操作流程 | [脚本操作手册](workflows.md)、`./navlab.sh --help`、[启动说明](../src/navlab_bringup/README.md)及菜单测试 | 菜单编号、等价命令、终端顺序、所需输入和结果路径 |
| 改归档、地图、轨迹或评估文件 | 本表、[地图说明](../src/navlab_mapping/README.md)、[评估说明](../src/navlab_evaluation/README.md) | 文件名、字段、版本、旧数据兼容与消费端 |
| 引入或升级上游库 | [版本清单](../src/third_party/third_party.repos)、[依赖说明](../src/third_party/README.md)、构建与适配测试 | 固定提交、恢复方法、实际编译和回归结果 |
| 新跑实验或变更评分口径 | 新增带输入、版本和参数的报告，更新相关索引 | 区分新测量与历史快照，保留旧报告原始数值 |

在根目录运行 `python3 -m unittest discover -s src/navlab_bringup/test -p test_module_io.py` 检查名称覆盖。类型、坐标系、语义和运行行为仍需审阅及相应的回放或节点测试。
