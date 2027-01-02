# NavLab 模块输入输出总表

[文档首页](README.md) · [系统架构](architecture.md) · [定位详细接口](localization_interfaces.md) · [离线后端](backend_design.md) · [更新清单](#更新清单)

**先看你要完成的任务。** 同一个里程计前端可以把输出交给建图记录器，也可以交给先验地图定位器。建图产生地图，定位加载一版已有地图。两者可以共用前端，不要求定位时再建一次图。

| 任务 | 启动前需要什么 | 运行时持续输入 | 最终得到什么 |
| --- | --- | --- | --- |
| A 采集 | Gazebo 场景、载体、采集航点或人工控制 | 运动指令、仿真时间 | 传感器观测和可复用的 MCAP 录包 |
| [下位机仿真](platform_interface.md) | BuildingFull，`control:=platform`，关闭巡航 | 机体系带戳平面速度 | 受限执行速度与命令状态 |
| B 离线建图 | 录包、前端选择、可选的融合或后端与精化配置 | 按时间读取点云，惯性前端还要 IMU | 轨迹、累计点云；选定阶段导出为独立三维地图版本 |
| C 先验地图定位 | 已导出地图，可选初始 `map → odom` 和配准方法 | 同戳的里程计位姿和机体系单帧点云 | 地图系机体位姿、定位诊断、可选的全局修正 TF |
| [地面分割与校验](#地面分割离线实验) | 前端归档或地图，按实验提供录包、索引或已有标签 | 离线读文件 | 逐点地面候选、来源摘要与评估结果 |
| [单层规划实验](#c4-单层静态规划实验) | 04 地图、起点和目标，可选 03 定位归档 | 实验栅格和规划请求 | 路径与评估结果，无控制命令 |
| [三维通行性实验](#三维通行性离线实验) | 已建 XYZ 地图。旧对照指定三维起终点，自动分层实验自行取点 | 离线读文件 | 通行图、楼层候选、静态路径与失败原因 |
| 独立评估 | 估计结果、参考轨迹或参考地图、运行记录 | 可直接读取文件 | 误差、地图质量、性能统计和图表 |

```mermaid
flowchart LR
  sim["倒装雷达转到载体系与 IMU 采集"] -->|录制| bag[("MCAP")]
  demo["快速开始 · 合成录包"] --> bag
  sim -->|实时| frontend["里程计前端"]
  loc -->|估计位姿与状态| trial["平地 A* · 平滑复核 · MPPI"]
  maps -->|04 栅格| trial
  sim -->|同步点云| trial
  trial -->|带戳速度| platform
  platform -->|反馈| trial
  driver["测试发送端"] -->|带戳平面速度| platform["Gazebo 运动插件 · 平台模式"]
  platform -->|执行速度与命令状态| driver
  platform -->|施加速度| sim
  bag -->|回放| frontend
  frontend -->|"位姿 + 机体系单帧点云"| record["建图记录器"]
  record -->|补扫归档| near["离线机腹间隙观测"]
  near --> check["同戳几何评分"]
  ref --> rigid["前缘雷达与躯干离线扫掠"]
  record -->|补扫和逐层绕行| rigid
  ref["真值与楼体网格"] --> check
  record -->|归档| rtabmap["RTAB-Map 可选"]
  bag -->|原生流程| native["GLIM / KISS-SLAM"]
  record -->|基础拼图| export["地图导出"]
  record -->|LIO 逐帧归档| fusion["多帧融合，可选近距过滤"]
  fusion --> export
  rtabmap --> export
  native --> export
  record -->|LIO 归档| refine["HBA 可选"]
  rtabmap --> refine
  native --> refine
  refine --> export
  export --> maps[("三维地图版本")]
  maps -->|04 完整 XYZ| trav["离线 PCT 或 DFKI 图与路径复核"]
  maps --> floors["离线 PCT 分层与双向路径复核"]
  fusion --> floors
  floors -->|固定上行路径和分层栅格| tower["分段平滑复核 · MPPI · 仿真升降"]
  frontend -->|同戳里程计差分| tower
  loc -->|位姿与诊断| tower
  tower -->|含升降速度，direct 模式| sim
  maps -->|北线上楼图与同系 PCT 栅格| body["机身硬约束与双向路径复核"]
  maps -->|完整 XYZ| labels["地面标签校验"]
  maps --> ground["地面标签归档"]
  ground -->|同序掩码| labels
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
| [启动与编排](../navlab.sh) · navlab_bringup | 用户、运行配置 | 场景或录包、运行模式、前端。可选 `--fusion`、后端、精化、采样间隔、`NAVLAB_DOMAIN_ID`。语言依次取全局 `--lang`、`NAVLAB_LANG`、系统语言 | 启动参数、运行目录、日志，ROS 域默认 168。将 `NAVLAB_LANG`（`en` 或 `zh`）传给菜单、子命令和容器。无效语言参数返回 2 | 仿真、回放、建图、评估。第 5 项可独立启动在线定位节点或离线复测。宿主机 `floors` 读取 PCD 与新目录，缺 PCT 环境时退出。不兼容的融合组合在启动前拒绝，容器不可用或构建失败时中止对应命令 |
| [场景准备](../src/navlab_simulation/scripts/prepare_scene.py) | Legbot_3D_Nav 固定提交的世界、楼体模型及网格，或已有五个资源文件 | `prepare-scene` 默认只检查。可选 `--download` 或 `--source` 本地仓库，`--dest` 指定 legbot 目录 | 宿主机 `~/Datasets/Gazebo/models/legbot` 下的 BuildingFull、Building 和 Building.dae，容器只读访问 | Gazebo 通过模型 URI 加载。文件缺失且未指定来源、下载失败或摘要不符时退出，已有文件不覆盖 |
| [预设录包](../experiments/forward_lidar/presets.py) | 已校验的场景、南线、北线、[北线补扫](../experiments/forward_lidar/north_survey.yaml)或[北线逐层绕行](../experiments/forward_lidar/north_loops.yaml)、仿真插件与带噪声 IMU | `record-preset` 接受一个或多个预设名，可选 `NAVLAB_DOMAIN_ID`。只读 `--list` 或 `--dry-run` 无需 ROS 和模型 | 每组输出 `bags/<实际包名>` 六话题 MCAP，`data/recordings/<实际包名>` 保存场景、航点、桥接配置和日志，核验通过后写 result.json | 供离线建图和复查。同名追加时间戳。未知或重复预设拒绝运行。预计空间不足时提醒，采集或核验失败停止本批，保留已有输出 |
| [仿真桥接](../src/navlab_simulation/config/bridge.yaml) · navlab_simulation | Gazebo 场景、传感器模型 | 默认倒装 180°，起始离地 0.50 m，两个 launch 入口可选 `imu_profile` 默认 `noisy`，默认 `control:=direct` 时运动插件接收 `/cmd_vel` Twist。平台模式只消费下表所列的带戳命令 | 内部 `/forward/points` PointCloud2（`forward_sensor`），另有 `/lidar/imu` Imu（`lidar_link`）、`/clock` Clock、`/ground_truth/odom` Odometry 和仿真 TF | 原生点云供转轴，其余供前端、巡航、录包、独立评估。桥接进程退出时结束仿真启动组 |
| [雷达转轴](../src/navlab_simulation/scripts/lidar_mount.py) | Gazebo 桥的 `/forward/points`，必须是小端 FLOAT32 XYZ，坐标系 `forward_sensor` | 默认倒装 180°，预设传入实际安装角。水平 0° 保留 XYZ，仅转换帧名 | `/lidar/points` PointCloud2，10 Hz，`lidar_link`，保留原时间戳和其他字段，可靠传输、队列 10 | 给前端、RViz 和录包。帧或字段异常时报错结束，标准 launch 同步关闭。旧包不再转轴 |
| [安装角实验](../experiments/forward_lidar/record.py) | BuildingFull、[北线航点](../experiments/forward_lidar/north.yaml)、Gazebo 桥 | 必填方向、全新包目录和工作目录。录制与核查默认倒装 180°、离地 0.50 m，`--height-m` 可选 0.50 或 0.70，按历史北线整体平移 Z。两者用相同的 `--pitch-deg` 选择绕 +Y 轴 30、45、90 或 180 度，`--inverted` 等价于 180 度。内部需要 `/forward/points`（PointCloud2，`forward_sensor`）及原时钟、IMU、真值与控制流。可用环境变量选择 ROS 域 | [转轴](../experiments/forward_lidar/points.py)后输出 `/lidar/points`（PointCloud2，`lidar_link`，原时间戳），与 IMU 等六话题写入 MCAP。场景和日志单独保留 | 供原读包节点和[离线核查](../experiments/forward_lidar/verify.py)。目录冲突、坐标系错误、子进程退出、超时或时序检查失败时中止，可能留下未通过检查的包 |
| [采集巡航](../src/navlab_simulation/scripts/follow_waypoints.py) | 航点配置、仿真桥 | 航点、`/ground_truth/odom`，可选 `NAVLAB_LANG` 控制日志语言 | `/cmd_vel` Twist，完成时日志包含 `[navlab:route_complete]` | 仿真运动插件和自动录包脚本。录包兼容旧版“全部航点完成”日志，1200 秒未等到完成信号时中止。该脚本依赖真值，仅用于采集 |
| [录包](../src/navlab_bringup/scripts/run_simulation.sh) | ROS 2 总线 | 未占用的包名，订阅上述传感器、时钟、真值、`/tf`、控制指令 | `bags/<名称>/` 下的 MCAP 与元数据 | 回放、原生建图、录包检查。包名无效或已占用时退出 |
| [快速开始样例](../src/navlab_bringup/scripts/synthetic_bags.py) | 内置三平面场景和两段平移轨迹 | 容器中的 ROS 2 Python 环境和新名称前缀，无可选参数 | `bags/<前缀>_{map,query}/`，各含 16 帧点云、IMU、时钟和真值 | 录包检查、建图与离线定位复测。前缀无效或任一目录已存在时拒绝写入。写盘中断可能留下部分数据 |
| [读包节点](../src/navlab_bringup/scripts/bag_source.py) | 录包、建图记录器 | 点云，按需读取 IMU，接收 `/mapping/paired` 确认 | 传感器话题与 `/clock`，结束时调用 `/mapping/finish`。有真值时提取 `ground_truth.tum` | 前端、记录器、评估。原录包的控制指令和仿真 TF 不送入估计器 |

## 下位机运动接口 v1

[控制约定](platform_interface.md) · [桥接类型与方向](../src/navlab_simulation/config/platform.yaml) · [仿真验收](reports/platform.md)。只在独立仿真启动时选 `control:=platform`。速度使用 `base_link` 的前、左、偏航三轴，单位 m/s、m/s、rad/s，共用仿真时间。桥端可靠、易失、队列 1。

| 模块 | 数据来源 | 必需输入与可选项 | 输出 | 下游与失败行为 |
| --- | --- | --- | --- | --- |
| [上位机测试脚本](../src/navlab_simulation/test/check_platform.py) | 脚本内置速度序列、仿真反馈，独立评分使用真值 | 空闲 ROS 域、BuildingFull、反馈速度与状态、`/ground_truth/odom`。无额外参数 | `/platform/cmd_vel` TwistStamped，约 20 Hz，另对旧入口做隔离测试 | 下发给平台桥，断言或等待失败时终止测试并关闭本次仿真 |
| [平台桥和执行端](../src/navlab_simulation/src/motion_system.cpp) | 上位机单一指令源、Gazebo 仿真时钟和模型参数 | 平台模式，运动需 `/platform/cmd_vel`。可选 `headless`、`rviz`，与 `follow:=true` 互斥 | 每步给载体施加速度。50 Hz 回传 `/platform/applied_velocity` TwistStamped 和 `/platform/status` String | 测试端与监视端。启动静止，非法命令或 0.50 s 未续期时受限制动，重复戳不续期，重置清空历史。平台桥退出时结束该启动组 |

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
| 基础拼图 `none`，默认 `first` | 建图记录器 | 前端位姿和扫描 | `odom` 系累计点云及前端轨迹 | 可直接导出，保留逐帧归档后也可重做优化 |
| [点云融合](../src/navlab_mapping/navlab_mapping/fusion.py) `multiframe`、`near20` | 离线 LIO 原始前端，含复用归档 | `run.json`、`frontend.tum`、全部同戳 `clouds/<ns>.pcd`，间隔 1。可选体素边长和近距过滤。真值仅随附供评估。与后端和 HBA 互斥 | `fusion/` 下的 `odom` 系 `map.pcd`、原 `frontend.tum`、含 `fusion` 字段的 `run.json`，有真值时复制 `ground_truth.tum` | RViz、地图导出、定位。未知融合方法在写出前拒绝。缺帧、坐标系不符或无有效点时中止，保留原归档，不发布融合结果 |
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
| 在线发布 | 定位器 | 当前修正量、里程计、配准状态 | `/localization/pose`（地图系机体位姿）、可选 `/tf`（`map → odom`）、`/localization/status` | 可视化、诊断与平地闭环实验。拒绝后暂停位姿和 TF，恢复成功后继续 |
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

[输入、版本、指标和复现](reports/ground_segmentation/README.md)。[分割接口](../src/navlab_perception/README.md#地面分割接口)保留完整 XYZ。整图和逐帧回放的同序标签供离线校验与复核，不发布 ROS 话题。规划中的在线环境感知仍未接通。

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [地面分割](../experiments/ground_segmentation/methods.py) | 单帧组取 03 的机体系 XYZ 按同戳 Point-LIO 姿态旋转至 odom 轴向，原点为传感器。整图组取 04 地图的室外部分。单位 m | 按组固定高度法、PCL 及 Patchwork++ 或 CSF，无运行时切换 | 每点一个布尔值，顺序与输入一致。只送评估器，原点云完整保留 | 无候选记录为空帧。输出越界、重复、形状或类型异常、中途修改输入均终止 |
| [实验与评分](../experiments/ground_segmentation/run.py) | 03 前端归档、同戳仿真真值、04 正式地图、PCL 适配库、全新输出目录。真值仅用于评分 | 无 | 逐帧 scans.csv、汇总 summary.json，供报告复核 | 缺帧、缺同戳位姿、地图校验失败、目录已存在时中止，可能留有部分文件。无参考点的比例记 null |
| [完整 PCD 分割](../experiments/ground_segmentation/full_map.py) | 04 正式地图版本，map 系 XYZ，单位 m | `--sources` 使用同版轨迹与帧索引过滤头顶回波，`--library` 加入 PCL 和 CSF，`--reference` 仅评分 | [离线复核](reports/ground_segmentation/full_map/README.md)读取 ground.pcd、remaining.pcd、masks.npz 和 summary.json。未选中不等于障碍 | 版本、索引、掩码或写盘复核异常时中止，已有输出目录不覆写 |
| [原始帧索引与评分参考](../experiments/ground_segmentation/map_reference.py) | 04 原包、同版地图、前端轨迹及同戳仿真真值 | 已有索引可跳过回放 | sources.npz 给分割器，真值仅用于独立参考掩码 | 缺帧、坐标或顺序不一致时停止 |
| [04 逐帧分割与拼图对比](reports/ground_segmentation/replay_04/README.md) | 04 录包、同戳 Point-LIO 轨迹与原始地图、PCL 适配库、全新目录。调平 XYZ 以雷达为原点，单位 m | `--reference` 仅用于回放结束后评分 | 对比 PCL、Patchwork++、CSF。输出 timing.csv、masks.npz（按地图点顺序）、summary.json，供离线评估与绘图 | 时戳或代表点不符、回放不完整、参考图不符时停止。已有目录不覆写 |
| [04 近场覆盖复核](reports/ground_segmentation/near_field_04/README.md) | 原始 04 录包、地图元数据、同戳前端姿态、评分用仿真位姿、PCL 适配库、新输出路径 | 无 | 各水平距离段的观测数和地面候选数，JSON 供离线复核 | 缺帧、位姿或地图不符时停止，不覆盖文件。无样本不判定 |
| [地面标签读取](../src/navlab_perception/navlab_perception/ground.py) | 三维地图版本、分割归档的 summary.json 和 masks.npz，显式指定 `view` 整图标签或 `pcl` 逐帧标签 | 兼容未带 schema 的旧归档 | 完整 map 系 XYZ（m）、同序布尔标签与来源摘要，供离线复核 | 文件缺失、地图或摘要不符、点序校验失败时抛出异常。整图单平面不能替代逐帧结果 |
| [04 楼梯入口回放](reports/terrain_04/approach/README.md) | 04 录包、同戳估计轨迹、地图、开源检测库、评分用仿真位姿、新目录 | 可选绘制时间轴 | 开源默认与适配两组上行候选，供离线评分。计分与制图兼容历史三组记录 | 地图不符、缺帧、窗口不完整或无有效越线时停止。未连续命中不报告提前量 |

[旧版地形分析报告](reports/terrain_04/automatic/README.md)保留测量值与复现版本。当前工程不再生成 `navlab.terrain.v1`。历史复核脚本只读取已有结果，不参与规划。

## C4 单层静态规划实验

[独立实验与复现](reports/navigation_04/README.md)在隔离 ROS 域运行，只产出评估数据。没有接入 `navlab.sh`、正式地图导出或运动控制。

| 模块 | 输入来自哪里 | 必需输入与可选项 | 输出 | 下游与失败行为 |
| --- | --- | --- | --- | --- |
| [平地投影](../experiments/navigation/grid.py) | 04 的 Point-LIO 地图库 | 完整 `building_full/v001`、固定参考高度和网格范围 | `ground.pgm`、`ground.yaml`、`grid.json` | 供 map_server 加载。地图校验失败、越界或输出目录已存在时停止，无地面证据且无障碍的格子保留未知 |
| [路径请求](../experiments/navigation/run.py) | map_server、实验用例，可选 03 定位归档 | `/map`、地图系起终点、[规划配置](../experiments/navigation/planner.yaml)。可选 `--replay` 额外读取同地图的 GICP 已接受位姿 | `/compute_path_to_pose` 返回路径或错误，保存 `paths.json` 和成功路径的 XY CSV | 仅供离线复核与制图。无效归档、地图不一致、超时或断言不符时实验失败，障碍和未知目标预期无路径 |
| [拱门复核](../experiments/navigation/arches.py) | 04 点云与入口路径 | 同版地图、栅格摘要、半径、入口路径 | `arches.json`、`arches.png` | 仅评估三处截面。缺少地面、顶部证据或未按预期穿过时停止，不反馈给规划器 |

## 实验用机身几何

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [共享圆柱](../experiments/body_geometry.py) | [支撑参考与米制默认值](body_geometry.md)，无需运行时输入 | 单图复核可指定半径、侧向余量、底部和顶部高度 | `support_cylinder_v1` 的 Body 参数供 PCT 和楼梯复核，半径供平地闭环、Nav2 插件与评分。静态 Nav2 配置由测试核对 | 非有限、半径非正、余量或底部为负、顶部不高于底部时拒绝。不会向 Gazebo 添加实体 |

## 闭环导航实验入口

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [统一启动和评分](../experiments/navigation/closed_loop.sh) | 已加载 Jazzy 和 NavLab 环境、独立本机 ROS 域、Nav2 插件与编译依赖、场景名 outdoor 或 tower、未使用的目录和下列场景输入 | [控制选项](../experiments/navigation/control_options.py)默认 `--controller mppi --smooth`，`--controller lookahead` 仅用于复现对照 | 在 build/navlab_trial_plugins 编译适配器，启动对应实验，结束后独立评分，写出 score.json | 构建、插件加载、运行或评分失败返回非零，不自动改用前视。历史命令见[运行说明](workflows.md#闭环导航实验) |

## 跨层在线跟踪独立实验

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [室外到四楼](../experiments/navigation/tower.py) | 北线绕行融合图 `north_loops_50/v001`、同版 PCT 上行 CSV、独立 ROS 域、BuildingFull、全新目录。实时读取 `/clock` Clock、`/localization/pose` PoseStamped 与 `/localization/status` DiagnosticArray | 默认分段平滑和 MPPI，依赖下行插件适配与同戳 `/lio/odom` Odometry。仅历史 `--controller lookahead --no-smooth` 可跳过两者 | 向 direct 载体发 `/cmd_vel` Twist，含升降速度。保存场景、控制与配准 CSV，另记 `/ground_truth/odom` 供评分 | 路径或地图不符则拒绝。未定位、定位拒绝或过期时发零速。越界、进程退出、超时则停止试验并保留日志 |
| [跨层插件适配](../experiments/navigation/tower_plugins.py) | 同版 grid.npz、地图点云、地图系 XYZ、[Nav2 扩展与配置](reports/mppi/README.md#复现)、仿真时间、定位位姿和连续 odom → base_link 位姿差分 | 默认 MPPI 在禁行格中心 0.30 m 内提高控制代价，`--legacy-costs` 复现旧值。`--controller lookahead` 用前视，均按同一规则平滑、限速和升降 | 分段平滑并复核的 reference.csv、plugins.json（新增 tracking_cost，旧版按 section）、mppi.csv 或 lookahead.csv。给实验发送端提供机体系 vx、vy、wz，另按原 Z 剖面给出仿真 vz | 无同步速度则零速。网格不匹配、平滑后无合格路径或插件运行异常则终止，运行中请求停车 |
| [独立评分](../experiments/navigation/score_tower.py) | 控制、真值、配准三份 CSV、同版地图点云、路径及建图首帧对齐归档。插件组另需上述三份输出 | `--output` 给历史数据指定新评分路径 | score.json 供[轨迹和到达核验](reports/tower/README.md)和[同路径控制对照](reports/search/controller.md)，不回传控制器 | 轨迹缺帧、未到达或未停稳时终止 |

## 平地闭环避障独立实验

[实验与复现](reports/avoidance/README.md)单独启动仿真、Point-LIO、3D-BBS 和 GICP。控制用估计值，真值仅用于复核。与接口测试脚本分开运行。

| 模块 | 来源与必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [仿真编排](../experiments/navigation/live.py) | 新目录、空闲本机 ROS 域、BuildingFull、04 地图、平台模式 | `--planner` 默认 `astar`，可选 `dijkstra`（同实现零启发）或 `scipy`（历史实现）。`--baseline` 关闭中途加箱，默认平滑加 MPPI，`--no-smooth` 跳过平滑，`--controller lookahead` 用前视，`--nav2-params` 可替换插件参数 | 默认在出发 4 s 后调用 Gazebo `/world/tower/create`，供模拟雷达观测。保存日志和轨迹 | 模型生成失败、子进程退出或墙钟 150 s 超时则中止并关闭实验 |
| [在线栅格与路径跟踪](../experiments/navigation/avoidance.py) | 04 栅格、固定目标、同戳 `/lidar/points` PointCloud2 与 `/localization/pose` PoseStamped、`/localization/status` DiagnosticArray、平台速度和状态 | 默认用下列平滑器与 MPPI，使用平台施加速度 | 八邻域 A* 默认生成地图系 XY 路径，平均 20 Hz 向平台发 `/platform/cmd_vel`。保存控制、规划、配准与新增占用记录，另存 settings.json（新增 controller，保留 mppi 和 smooth）和 timing.csv | 首次定位前静止。启动控制后无路、定位未接受、配对数据达到 350 ms、定位诊断达到 1.6 s 或平台状态异常则发零速。无速度反馈时由插件超时制动 |
| [Nav2 插件适配](../experiments/navigation/plugins.py) | [Jazzy 插件与编译扩展](reports/mppi/README.md#复现)、地图系路径、在线代价地图。MPPI 还用地图系位姿、仿真时间和机体系 `/platform/applied_velocity` | [默认参数](../experiments/navigation/nav2_trial/params.yaml)可替换。可只用平滑或只用 MPPI | Constrained Smoother 输出地图系路径供跟踪，MPPI 输出机体系 vx、vy、wz 给原发送端。参数和原路径另存 plugins.json | 启动缺依赖则终止。运行期插件失败、路径检查失败或指令非有限则请求停车并退出 |
| [室外固定路线跟踪](../experiments/navigation/live.py) | 上述加箱仿真和在线栅格，`--replay-plans` 读取已有 plans.json 的起步和改道两条 map 系 XY 路径（m） | 默认 MPPI，`--controller lookahead` 用前视。与无箱、再次平滑和非默认搜索选项互斥 | 实时阻挡触发切换，跳过搜索与平滑，向同一平台发令。settings.json 记录 replay 和输入位置，沿用原轨迹和[评分](reports/search/paired.md) | 归档无效、请求第三条路线、目标不符、距最近参考点超过 0.20 m 或当前栅格净空不足 0.72 m 则中止，运行中请求零速 |
| [纯平滑对比](../experiments/navigation/compare_smoothing.py) | box1 加箱栅格、命中格、设置与计划，北线地图、PCT 栅格和上行路径，tower2 插件记录与参考路径，Nav2 扩展和配置，新输出目录 | 无 | 室外 XY、跨层地面 XYZ 路径 CSV（m）和 results.json 供[离线报告](reports/search/smoothing.md)，不发控制指令 | 纯平滑跨层进入禁行格时记录位置。输入校验失败、无合格回退路径或无法复现归档时退出 |
| [原始路径对比](../experiments/navigation/compare_search.py)与[跨层搜索对比](../experiments/navigation/compare_pct_search.py) | 平地读取未平滑的历史 ground.pgm、plans.json 和 hits.csv。跨层读取固定北线 PCT 栅格、源码、地图、上行路径，依赖 g++ 和 Eigen。分别传入新目录 | 无 | 原始路径 CSV、搜索与折角统计 results.json，供[对照报告](reports/search/README.md) | 归档无法复现、构建或路径校验失败则退出，不改上游源码 |
| [控制统计](../experiments/navigation/compare.py) | 新版两次规划的加箱运行目录、score.json、settings.json、truth.csv、control.csv、plans.json、timing.csv | 插件组另读 plugins.json | 标准输出 JSON，供离线比较控制开销、跟踪和运动平顺性 | 缺少必需记录、真值缺帧或规划次数不符则停止。旧版归档仍用原几何评分 |
| [几何评分](../experiments/navigation/score_live.py) | 运行目录、`/ground_truth/odom` 归档及 BuildingFull 模型 | 加箱时另读箱体 SDF 与创建记录 | 生成 score.json、obstacles.json 供人工复核 | 真值缺帧、模型不匹配、未停稳、净空或到达检查失败则中止，不向控制器反馈 |

## 三维通行性离线实验

[04 复现与测量](reports/traversability_04/README.md)使用 map 系米制 XYZ。[自动分层](reports/auto_floors/README.md)还可直接读取融合阶段的 odom 系地图，各自保留输入坐标系。实验不订阅 ROS 话题，不改变定位地图，不向 Nav2 或控制器发送路径。

| 模块 | 来源和必需输入 | 可选项 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [PCT 层析](../experiments/traversability/tomograms.py) | 04 正式地图、固定源码、CuPy 与 GPU、新目录 | 指定参数组 | NPZ 地面高度、上方高度、代价与 JSON，供原生 A* 查询 | 地图摘要不符、目录已存在或计算失败则中止。缺地面格在查询前禁用 |
| [自动分层与寻路](../experiments/traversability/auto_floors.py) | 地图库或融合阶段的二进制 XYZ PCD（米，Z 向上）、PCT 源码及原生 A* 库、CuPy 与 GPU、新目录 | `./navlab.sh floors` 用 `NAVLAB_PCT_ROOT` 指定依赖目录，启用 `--plot`。直接运行脚本可给 `--root` | `grid.npz`、`floors.npz`、`results.json` 和成功路径 XYZ CSV，供离线复核 | 输入无效、目录冲突或依赖异常时中止。可疑顶面另列，少于两层不查询，端点无效、无有效路径或高差超限时不写对应路径 |
| [楼层截面图](../experiments/traversability/floor_sections.py) | 自动分层结果目录、原 PCD、Pillow 与 Noto Sans CJK | 可给同场景同坐标的 `--baseline` 旧目录 | 单图 `floors.png` 或同网格的 `comparison.png` 供人工复核，无控制输出 | 摘要不符、对照网格或楼层不匹配、目标图已存在则拒绝出图。保留分层结果 |
| [DFKI 扩展](../experiments/traversability/expand.sh) | 同版 PCD 副本、编译好的生成器、内置种子与参数、新目录 | 无 | 节点、分类、失败原因与有向连接，给离线 Dijkstra | 摘要或范围不符、空图或写入失败时退出，保留部分文件 |
| [查询](../experiments/traversability/routes.py)与[复核](../experiments/traversability/audit.py) | 对应通行图、原生 A* 库、预设地面起终点、新目录。复核另读原图和场景 SDF | 独立制图 | 请求状态、成功路径 CSV、净空与踏面统计供开发者复核 | 拒绝缺失或阻断的端点，搜索无解不写路径。地图摘要不符时停止复核 |
| [单图机身硬约束](../experiments/traversability/north_body.py) | 北线 90° 竖装 0.70 m 上楼 v001 完整 XYZ、前端及真值首个共同位姿、v1 的 grid.npz 与 result.json、原生 A* 库和新输出目录 | 半径、侧向余量、机身底部与顶部相对地面高度，均为米。可给场景 SDF 供事后圆柱复核 | 04 初始雷达系的地面 XYZ 路径 CSV 和 results.json，供[单图双向对照](reports/forward_lidar/body.md)，不发控制指令 | 地图或栅格摘要不符、尺寸无效、输出目录冲突时终止。端点无效、无路或线段碰撞时该请求无路径，不挪动端点 |
| [前缘雷达与躯干](../experiments/traversability/front_body.py) | 北线补扫、逐层绕行的 0.50 m 倒装归档和 50 Hz 真值、楼体模型、[FrontBody](../experiments/body_geometry.py)、新目录。默认另需补扫 10 Hz 点云与里程计 | `--scene` 指定模型，`--center-track` 固定原支撑路线并跳过观测复用 | 世界系盒心与间隙 CSV、几何及帧间检查 JSON，光心组另存观测 CSV。只供[离线复核](reports/stair_body/front.md) | 输入校验不符、缺帧或输出冲突时停止，可能保留部分结果。缺测为未知，细分后仍不能排除的区间保留未决 |
| [单帧和短窗机腹复核](../experiments/traversability/scan_body.py) | 北线补扫 0.50 m 的 Point-LIO 前端归档、10 Hz 同戳机体系点云与位姿、新输出目录。评分需同戳真值与 BuildingFull 网格 | `--folder` 与 `--scene` 指定输入目录 | `frames.csv` 和 `results.json` 供[离线对照](reports/stair_body/README.md#v3-独立上楼录包)，不发控制指令 | 缺帧、输入不符、窗口超出裁剪范围、中面或顶部接触、输出冲突时停止。无下方回波记缺测 |
| [楼体网格复核](../experiments/traversability/stair_body.py) | 北线逐层绕行 v2 分层目录、融合 PCD 及归档、前端与真值轨迹、BuildingFull 模型和新目录 | `--folder` 和 `--scene` 指定分层与模型目录 | 世界系逐段间隙 CSV 与 results.json，供[机身碰撞复核](reports/stair_body/README.md)，不控制平台 | 资源或地图校验不符、缺少支撑参考或目录冲突则停止。碰撞保留并标出，未完成时可能保留部分输出 |
| [安装角单图复测](../experiments/forward_lidar/plan.py) | 对应北线 0.70 m 上楼 v001 和首帧对齐数据、原 PCT 依赖及 GPU、北线 v1 的网格中心与请求、全新输出目录 | `--pitch-deg` 指定同名地图，默认 180 度，SDF 仅供事后核对圆柱 | 独立重建 grid.npz，保存 inputs.json、results.json 和有效路径 CSV，供[倒装](reports/forward_lidar/inverted.md)与[斜装](reports/forward_lidar/tilt.md)对照 | 依赖或校验失败则终止，保留已产生的文件。端点高度容差 10 cm，不替换端点，机身约束失败不输出路径 |
| [安装角端点诊断](../experiments/forward_lidar/diagnose.py) | 单图复测目录、同版地图与归档、A* 库、输出根目录 | SDF 仅供事后核对圆柱 | 分别写入 bottom17 和 bottom20 的结果与路径，fixed 保留原请求，near 单独尝试同图邻近有效格，供斜装失败定位 | 摘要不符、子目录已存在时停止。找不到邻近格时保留无效状态，无有效路径不写 CSV |
| [三楼转角追溯](../experiments/forward_lidar/landing.py) | 斜装单图复测目录、地图、同戳真值、逐帧机体系 PCD、A* 库、新 CSV 路径 | 可同时给多个复测目录 | 打印分段通行结果，按观察方向输出时间、点数与高度中位数，供[误差定位](reports/forward_lidar/tilt.md) | 摘要、时间或地图点配对失败、探针无效时停止，拒绝覆盖 CSV |
| [北线轨迹对比](../experiments/forward_lidar/compare.py) | 四个安装角的上楼 v001、各自原始归档同戳真值、两组斜装的逐帧点云、新 CSV 路径 | 无 | 输出位置误差、走廊位移、各楼梯误差，供离线对照 | 地图校验、时间配对、窗口或有限性检查失败则停止，拒绝覆盖 CSV |
| [倒装高度评分](../experiments/forward_lidar/height_eval.py) | 上楼前端 v001、同戳真值和全帧归档、实验目录、评分阶段。后端阶段另需对应全帧结果 | 无 | 先构建参考云和转角观测，再按阶段保存轨迹和地图评分 CSV，供[高度对照](reports/forward_lidar/height.md) | 地图、时间、输入轨迹或归档不匹配时停止，拒绝覆盖评分 |
| [倒装高度规划](../experiments/forward_lidar/height_plan.py) | 同一阶段的地图与轨迹、首帧真值、北线 v1 的请求与网格中心、PCT 依赖及 GPU | SDF 供事后圆柱复核 | 分阶段保存网格、原请求状态与有效路径，供同图双向对比 | 沿用单图复测的输入和碰撞检查，端点无效或搜索失败不写路径 |

## 规划中的模块

以下只约定数据需求，话题名、消息类型和频率尚未定稿。

| 模块 | 预期输入 | 预期输出 | 下游 |
| --- | --- | --- | --- |
| 机器人描述 navlab_description | 实测外形、传感器安装标定与关节状态 | 机体到各传感器的静态外参、[躯干与附件碰撞体、腿部包络和支撑区](body_geometry.md) | 输入适配、感知、规划 |
| 环境感知 navlab_perception | 机体系扫描、外参、运动估计 | 障碍物与局部可通行性观测 | 滚动局部地图、避障 |
| 滚动局部地图 navlab_mapping | 连续位姿、局部环境观测 | 机器人附近的可通行区域与障碍信息 | 局部规划 |
| 分层导航地图 navlab_mapping | 版本化三维地图、楼层范围、通行条件 | 楼层栅格、地图原点与分辨率、跨层连接 | 全局规划 |
| 跟踪丢失检测与自动寻回 navlab_localization | 先验地图、当前扫描或短时子图 | 经过验证的初始地图系位姿或失败状态 | 持续定位 |
| [导航任务与安全管理](../src/navlab_navigation/README.md#统一导航接口草案) | 地图版本、目标、平台能力和定位健康状态，可选取消或抢占 | 任务状态与进度，取消、超时、失定位或不支持路段时停车 | 规划器、控制器和上层任务 |
| 全局规划 navlab_navigation | 三维起终点、分层导航地图、机身包络，可选带有效期的阻断区域 | 带版本、层与通行方式的 XYZ 路径，无路报告失败 | 分段与平滑 |
| 分段与平滑 navlab_navigation | 全局路径、地面高度、层内代价、机身约束，可选平滑参数 | 保留高度与连接的参考路径，校验失败则拒绝下发 | 局部控制 |
| MPPI 局部控制 navlab_navigation | 路段、同层局部障碍、位姿、施加速度和平台状态，可选速度上限 | 机体系平面速度和受阻位置，持续阻断反馈全局重算。输入过期或无安全指令时请求停车 | 平台接口与任务管理，楼梯执行适配待定 |

[navlab_interfaces](../src/navlab_interfaces/README.md)负责共享消息定义，[third_party](../src/third_party/README.md)提供固定版本的上游源码。它们提供开发依赖，不单独发布运行时数据。

## 开发验证

| 工具 | 入口 | 必需和可选输入 | 输出与下游 | 失败行为 |
| --- | --- | --- | --- | --- |
| [工作区测试](../src/navlab_bringup/scripts/test_workspace.sh) | `./navlab.sh test` | Jazzy 容器、工程与已恢复的上游源码。无需录包、地图或可选实验轮子 | 增量构建结果和各组单元测试输出，供开发者检查 | 构建、加载安装包或任一组测试失败时以非零状态退出。不会启动导航或仿真 |

## 更新清单

改动接口时在同一变更中更新受影响的行，同时核对生产者和消费者。只改内部实现且输入、输出和行为均未变化时，不需要重写接口表。

| 什么时候改 | 同步更新什么 | 重点核对 |
| --- | --- | --- |
| 新增、拆分、移除模块，或规划功能接通 | 本表、[系统架构](architecture.md)、[中文首页](../README.zh-CN.md)与[英文首页](../README.md)的进度 | 上下游、运行入口、已实现与规划边界 |
| 改话题、服务、TF、时间戳、数据格式或失败行为 | 本表、相关模块 README、[定位接口](localization_interfaces.md)中受影响的部分 | 发布与订阅双方、类型、单位、坐标系、QoS、超时与降级 |
| 增减算法、数据源、参数、默认值或兼容组合 | 前端注册表、对应配置和接口文档、[启动说明](../src/navlab_bringup/README.md)或[后端设计](backend_design.md) | 哪些输入必需、可选、互斥，默认行为是否改变 |
| 改根脚本菜单、命令参数或操作流程 | [脚本操作手册](workflows.md)、`./navlab.sh --help`、[启动说明](../src/navlab_bringup/README.md)及菜单测试 | 菜单编号、等价命令、终端顺序、所需输入和结果路径 |
| 改归档、地图、轨迹或评估文件 | 本表、[地图说明](../src/navlab_mapping/README.md)、[评估说明](../src/navlab_evaluation/README.md) | 文件名、字段、版本、旧数据兼容与消费端 |
| 引入或升级上游库 | [版本清单](../src/third_party/third_party.repos)、[依赖说明](../src/third_party/README.md)、构建与适配测试 | 固定提交、恢复方法、实际编译和回归结果 |
| 新跑实验或变更评分口径 | 新增带输入、版本和参数的报告，更新相关索引 | 区分新测量与历史快照，保留旧报告原始数值 |

在根目录运行 `python3 -m unittest discover -s src/navlab_bringup/test -p test_module_io.py` 检查名称覆盖。类型、坐标系、语义和运行行为仍需审阅及相应的回放或节点测试。
