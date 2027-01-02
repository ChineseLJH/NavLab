# navlab.sh 操作手册

[文档首页](README.md) · [根脚本](../navlab.sh) · [模块输入输出](module_io.md) · [定位接口](localization_interfaces.md) · [常见问题](#常见问题)

在 **NavLab 仓库根目录**运行 `./navlab.sh`。按任务选入口，已有录包或地图时可以直接跳到对应步骤。

| 我手上有什么 | 我想做什么 | 菜单路径 | 结果 |
| --- | --- | --- | --- |
| 已构建工作区，手头没有数据 | [用两份合成录包跑通建图与定位](../README.zh-CN.md#2-生成两份录包) | 在容器运行示例命令 | 三维地图、定位轨迹和误差 |
| 已恢复上游源码 | [增量构建和单元测试](#开发环境与测试) | 命令行 `./navlab.sh test` | 各组测试结果 |
| 只有仿真环境 | [录制默认南线](#采集录包) | 1 → 三个终端分别选 1、2、3 | `bags/<包名>/` |
| 想重录南线或北线实验 | [按包名查角度、高度和方向](reports/forward_lidar/README.md#录包命名) | [1 → 5 按预设自动录包](recording.md) | MCAP、航点、场景和日志 |
| 已有录包 | [生成三维地图](#离线建图) | 2 → 1 | `data/mapping/` |
| 录包或 Gazebo | [边运行边看点云](#实时建图) | 2 → 2 | RViz 和前端结果 |
| 已归档的单帧点云和轨迹 | [复用归档做融合](#点云融合)或[换后端重新优化](#重新优化) | 2 → 3 | 新的实验目录 |
| 一份带真值的录包 | [比较五条建图路线](#批量评估) | 3 → 1 | `data/benchmarks/` |
| 满意的建图结果 | [导出定位地图](#地图管理) | 4 → 1 | `maps/<地图名>/vNNN/` |
| 正式地图和运行中的前端 | [在线定位](#在线定位) | 5 → 1 | 地图系位姿、TF、诊断 |
| 正式地图和另一次前端归档 | [离线比较定位算法](#离线复测) | 5 → 2 | `data/localization/` |

**从头走一遍**，按「1 采集 → 2 建图 → 4 导出 → 5 定位」操作。要做离线复测，在同一场景独立录两次。第一包建图并导出，第二包只跑前端并保留逐帧点云，最后在 **5 → 2** 里把两者配起来。第 3 项用于比较建图路线，可按需运行。第 6 项导航尚未开放。

## 第一次使用

### 在哪里执行

- **宿主机**先进入仓库，例如 `cd ~/Projects/NavLab`。脚本用 `docker exec` 进入已运行的 `lidar-simulation` 容器。用 `docker ps` 查看状态。已有容器停止时可执行 `docker start lidar-simulation`。
- **开发容器**内进入 `/workspace`，执行相同的根脚本命令。首次准备环境、第三方源码和场景资源见[快速开始](../README.zh-CN.md#快速开始)。录包、实验和正式地图都由本地生成，仓库不附带这些数据。
- 打开菜单、列出地图和预览建图配置可在宿主机完成。读 YAML 需要 PyYAML，导出和校验地图需要 Python 3.11+ 和 NumPy。执行 ROS 任务时，脚本会按需构建缺失的工作区目标。可选后端需要[单独准备](#后端准备)。

以下命令可以先了解本机有什么数据，不会发起建图或定位。

```bash
./navlab.sh --help
./navlab.sh maps list
./navlab.sh maps runs pointlio
```

### 开发环境与测试

[开发容器](../.devcontainer/devcontainer.json)和根脚本沿用容器名 `lidar-simulation`。Linux 上 Dev Containers 将 `ubuntu` 的 UID、GID 与宿主机用户对齐。宿主机根脚本也以 `ubuntu` 进入容器，避免工作区产生 root 文件。Gazebo 和 ccache 分别使用 `navlab-gazebo-cache`、`navlab-ccache` 两个独立卷。项目所需的外部模型仍从 `~/Datasets` 只读挂载。

从旧配置升级时，先保存旧容器可写层中需要的临时文件，再在 VS Code 执行 **Dev Containers: Rebuild Container**。仅启动旧容器不会更新默认用户、ROS 域或挂载。工作区的绑定目录和旧缓存卷保留，新卷初次使用时不含旧缓存。旧环境留下的 root 文件可能阻止普通用户增量构建，检查报错指向的具体输出目录和属主。

日常根脚本和新容器里的 `ros2` 默认使用域 168。要隔离实验，在同组终端同时设置 `export NAVLAB_DOMAIN_ID=177 ROS_DOMAIN_ID=177`。前者指定根脚本使用的域，后者供直接启动的 ROS 命令使用。

```bash
./navlab.sh test
```

该命令会增量构建 `src/navlab_*` 中的工程包，加载安装环境，分别运行工程和[独立实验](../experiments/README.md)单元测试。首次构建前按[快速开始](../README.zh-CN.md#快速开始)恢复第三方源码，缺少编译依赖缓存时可能需要联网。测试不依赖本地录包、场景或正式地图，任一组失败即中止。[合成录包回归](../src/navlab_bringup/test/test_mapping_pipeline.py)、[定位节点测试](localization_interfaces.md#6-构建与运行)和 [Nav2 路径验证](reports/navigation_04/README.md)需要隔离运行，单元测试不会启动它们。

### 结果放在哪里

| 目录 | 用途 |
| --- | --- |
| `bags/`、`maps/` | 本机原始录包和正式定位地图版本 |
| `data/mapping/`、`data/localization/`、`data/benchmarks/` | 单次建图、定位复测、批量评估。地图清单和回放可能引用原路径 |
| `data/<前端>/`、`data/backend/` | 直接调用独立前端或后端的默认输出，详见[独立前端入口](../src/navlab_bringup/README.md#独立前端入口)和[后端设计](backend_design.md#运行) |
| `data/perception/`、`data/navigation/` | 离线感知和独立规划的测量输出，每次使用新目录 |
| `build/`、`install/`、`log/` | 工作区构建、安装和日志。构建目录还包含独立后端环境和依赖缓存，清理前检查恢复成本 |

上述目录不随 Git 分发。临时验证使用 `mktemp -d`，需要保留的实验脚本放在 [experiments/](../experiments/README.md)，测量结果与图表另记在 [docs/reports/](reports/)。

### 选择语言

用 `./navlab.sh --lang zh` 打开中文菜单，或用 `./navlab.sh --lang en` 打开英文菜单。单次切换时把参数放在子命令前，例如 `./navlab.sh --lang zh mapping --help`。要让当前终端一直使用中文，执行 `export NAVLAB_LANG=zh`。

命令行参数优先于 `NAVLAB_LANG`。两者都没有设置时，依次读取 `LC_ALL`、`LC_MESSAGES`、`LANG` 中第一个非空值。中文环境显示中文，其他环境显示英文。菜单启动的子命令和容器会继承语言选择。ROS 和第三方日志可能使用各自的语言。录包名、地图标识、实验数据和生成的报告沿用原格式。

### 菜单怎么操作

运行 `./navlab.sh` 后输入编号。选项带方括号时，回车使用默认值。只有一个候选时，部分步骤会自动选中。启动建图、定位等任务前，菜单会打印对应的命令，后续可直接复制执行。任务结束后再次运行 `./navlab.sh` 打开主页。

| 操作 | 用法 |
| --- | --- |
| `b`、`q`、主页 `0` | 回主页、退出、退出 |
| `/pointlio building_full` | 在实验或地图分页列表中同时匹配两个关键词 |
| `/`、`n`、`p` | 清空筛选、下一页、上一页 |
| `Ctrl+C` | 停止正在运行的进程。正在写盘时请等待终端返回，随后核对保存状态 |

列表编号会随新增实验变化，按**包名、前端、时间戳、地图版本**核对。普通的录包选择列表直接输入编号。

## 离线复测

[南线历史录包](reports/forward_lidar/README.md#南线历史录包)中，04 对应 `building_full_south_upright_ascent_noisy`，03 对应 `building_full_south_upright_ascent_ideal`。两包都是水平正装 0.70 m。03 用理想 IMU 且有缺样，仅用于复现这组历史结果。旧目录名在本机保留为软链接。已有归档按原名查找，新建图归档跟随实际传入的包名。

**最快体验定位的一条路线。** 已有 `building_full/v001` 和 `building_full_03` 的 Point-LIO 归档时，可以直接从这里开始。示例中地图由 `building_full_04` 建成，查询数据取自另一次同起点、同朝向的录制。

1. 运行 `./navlab.sh`，选 **5 先验地图定位 → 2 离线复测**。
2. 选择地图版本 `building_full/v001`。菜单会校验地图文件。
3. 输入 `/building_full_03 pointlio`，选择含 `clouds/` 的前端归档。本机示例路径以 `20261227_083143_812205/frontend` 结尾，共 2,745 个配对位姿。相同包名和帧数可能对应多次实验，请核对路径。
4. 在「定位算法」处按回车选 **1 全部**，依次运行 GICP、VGICP、NDT-OMP。也可以只选一种。在「初始修正」处回车选 3D-BBS，复现旧版同起点测试可选单位变换。等待终端打印 `定位复测结果` 和文件路径。

**如何看结果**　打开 `data/localization/<时间戳>/results.json`。先看 `skipped_updates`（初始阶段尚无修正量的尝试次数）与 `first_stamp_ns`（修正轨迹起始时间），再比较各算法的 `rmse_cm`、`p95_ms` 和 `accepted`。耗时覆盖所有尝试，包括初始化失败。轨迹误差只从有修正量起计算。若状态为 `uninitialized`，全程没有有效修正，只有计时和诊断可供分析。接受次数要与 `updates` 一起看，收敛仍可能存在定位误差。逐帧原因在 `<方法>.jsonl`，轨迹在 `<方法>.tum`。[自动初始化实测](reports/bbs_initialization/README.md) · [已知初值实测](reports/localization_03/README.md)。

以下路径来自本机示例。换工作区后用 `maps runs` 查找对应的前端目录。输出目录必须尚未创建。`--stride` 必须是查询归档 `archive_stride` 的正整数倍。示例每 10 帧配准一次，共 275 次。

```bash
./navlab.sh maps runs building_full_03 pointlio
query=data/mapping/building_full_03/20261227_083143_812205/frontend
out="data/localization/replay_$(date +%Y%m%d_%H%M%S)"
./navlab.sh localize --replay building_full/v001 "$query" "$out" \
  --methods gicp vgicp ndt --stride 10
```

在容器的同一个终端可选运行 `python3 src/navlab_localization/benchmark/plot.py "$out"`，生成 `curves.png`。若前面在宿主机运行，进入容器后需用实际结果目录重新设置 `out`。

**为什么归档没出现在列表里？** 菜单会排除与建图来源路径相同的录包。查询归档要有单帧点云、前端轨迹和真值，建图来源目录也要保留真值。只在选择单位变换时要求两次原点与朝向一致，对应命令行 `--init identity`。仅有另一份原始录包时，先执行[离线建图](#离线建图)生成查询归档，无需再导出一版地图。

## 在线定位

在线定位需要一个发布 `/lio/odom` 和 `/lio/cloud_body` 的前端。定位节点加载正式地图，按同一时刻的位姿和点云更新 `map → odom`。**先让定位器就绪，再开始回放**，这样可以收到起步阶段的数据。

### 终端一　加载地图

选 **5 先验地图定位 → 1 在线定位 → 地图版本 → 定位算法 → 初始修正**。默认选择 `gicp` 和「3D-BBS · 自动全图搜索」。

- 地图原点与本次里程计原点、朝向一致时，选「单位变换」。对应参数 `-p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]"`。
- 已知偏移时，选「手动输入」，依次填写 `x y z qx qy qz qw`，用空格分隔。平移单位为米，四元数模长为 1。输入的是 `map → odom`。只有机体初始位姿时，先按[坐标变换说明](localization_interfaces.md#1-数据流与坐标系)换算。
- 未知起点可保持静止，让前端先确定重力方向。省略初值，节点自动搜索整张地图，首次精配准通过后切换到持续跟踪。

```bash
./navlab.sh localize --ros-args \
  -p map_id:=building_full/v001 -p method:=gicp \
  -p update_hz:=1.0
```

看到 `gicp ready on building_full/v001` 后，保持终端运行。首对数据立即配准，之后默认按传感器时间每秒最多尝试一次。已有其他节点发布 `map → odom` 时，可追加 `-p publish_tf:=false` 避免重复发布。

### 终端二　提供前端数据

已有同域前端时跳过这一步。此处用建图原包演示链路，独立跨趟评估见历史定位报告。用录包做演示时，选 **2 建图 → 2 实时建图 → rosbag 回放 → building_full_south_upright_ascent_noisy → pointlio → 开始运行**。这条命令同时启动回放、前端和建图记录器，会产生一份新的建图实验。

```bash
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --mode realtime --frontend pointlio --rviz
```

### 终端三　确认全局定位

在加载了 ROS 2 的容器终端执行。下面的 168 与根脚本默认值一致，使用自定义域时相应修改。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=168
ros2 topic echo /localization/status --once
ros2 topic echo /localization/pose --once
ros2 run tf2_ros tf2_echo map base_link
```

- `accepted` 表示通过配准门限。地图系位姿会继续随配对帧更新。建图 RViz 默认在 `odom` 系显示，观察全局结果应检查上述话题和 TF。
- `no_support`、`not_converged` 等表示本次未接受。节点保留之前的修正量，暂停发布位姿和 TF，等下一次成功再恢复。持续失败时检查地图和初值。
- 等回放保存完成，关闭 RViz，再用 `Ctrl+C` 停止定位器和 TF 查看器。重新从头播放录包时重启定位器，避免时间戳回退。需要落盘的定位轨迹与评分时使用[离线复测](#离线复测)。

## 下位机仿真

单独测试平面运动可运行 `./navlab.sh simulation control:=platform`。保持 `follow:=false`，由一个发送端提供带仿真时间戳的 `/platform/cmd_vel`。详见[接口、反馈与停车行为](platform_interface.md)和[独立验收命令](reports/platform.md)。下方采集流程使用默认 `control:=direct`。

## 闭环导航实验

[统一脚本](../experiments/navigation/closed_loop.sh)在 Jazzy 容器里编译 Nav2 适配器，依次启动独立仿真、在线定位与控制，退出后运行评分。室外和跨层都默认启用 Constrained Smoother、路径复核和 MPPI Omni。前视仅作历史对照。控制器加载或求解失败时终止，运行中请求零速，不自动切换控制器。

先准备已构建的工作区、GPU 渲染、[BuildingFull 场景](recording.md)、CMake、pybind11-dev 和 [Jazzy 插件](../src/third_party/README.md)。室外需要 [04 地图](reports/avoidance/README.md#复现)，跨层另需[北线地图、PCT 栅格、上行路径和建图归档](reports/tower/README.md#控制和复现)。在仓库根目录选择空闲本机域，按场景单独执行，每次换新目录。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=210 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
experiments/navigation/closed_loop.sh outdoor data/navigation/outdoor_run
experiments/navigation/closed_loop.sh tower data/navigation/tower_run
```

| 场景 | 默认行为 | 可选对照 |
| --- | --- | --- |
| outdoor | 平台模式，4 s 加箱，实时阻挡触发 A* 重算，按平台反馈求机体系平面速度 | `--baseline` 不加箱，`--no-smooth` 用原始路径，`--nav2-params FILE` 换插件参数，`--replay-plans FILE` 直接复用两条参考线，跳过搜索与平滑 |
| tower | direct 仿真，按高度分段复核既有 PCT 路径，用同戳里程计差分速度和分段代价图，独立升降 | `--legacy-costs` 复现原 MPPI 代价图。MPPI 必须使用已平滑复核的参考线。跨层没有在线避障和重规划 |

两个脚本共用 `--controller mppi|lookahead`。默认等价于 `--controller mppi --smooth`，回放例外。仅用 `--controller lookahead` 可在相同平滑线上做前视对照，加 `--no-smooth` 复现原始前视。旧室外 `--mppi` 保留仅使用 MPPI 的含义，加 `--smooth` 才同时平滑。旧跨层 `--nav2` 和 `--smooth-lookahead` 分别选择 MPPI、平滑前视。复现旧跨层 MPPI 测量还需 `--legacy-costs`。

运行后检查输出目录的 score.json、控制日志和[复测结果](reports/search/defaults.md)。评分中的仿真真值不回传给控制器。室外平台接口与跨层自由载体的能力边界见[模块输入输出](module_io.md#闭环导航实验入口)。

## 采集录包

**单终端预设**　先在宿主机执行 `./navlab.sh prepare-scene --download`，已有模型可用 `--check`。选 **1 → 5 按预设自动录包**，或执行 `./navlab.sh record-preset south_short` 试录南线短包。用 `north_inverted_50` 录北线倒装上楼，`north_survey_50` 在相同安装下补扫二、三楼，`north_loops_50` 一楼直入、二楼绕隔间、三楼绕厅从另一侧上楼、四楼绕行后停在中央，`south_upright_70` 录旧 04 的水平配置。所有预设使用带噪声 IMU，同名另存。见[完整配置与核验](recording.md)。

**手动三终端默认走南线上楼**，雷达倒装 180°，扫描中心室外离地 0.50 m。启动时可选带噪声 `noisy` 或理想 `ideal`，默认 `noisy`。`record NAME` 只指定保存名称，`follow` 使用[南线航点](../src/navlab_simulation/config/waypoints.yaml)。北线各组另见[录包参数表](reports/forward_lidar/README.md#北线录包与参数)。

先确保 Gazebo 场景可用。打开三个位于仓库根目录的终端，按下表顺序运行，各终端都从菜单 **1 仿真与数据采集** 进入。示例包名 `building_full_south_inverted_h50cm_ascent_noisy_repeat` 必须未被使用。

| 终端 | 子菜单 | 等价命令 | 进入下一步的条件 |
| --- | --- | --- | --- |
| 一 | 1 启动 Gazebo → noisy | `./navlab.sh simulation imu_profile:=noisy` | 场景加载完成，传感器稳定，载体静止 |
| 二 | 2 开始录包 | `./navlab.sh record building_full_south_inverted_h50cm_ascent_noisy_repeat` | 录包端已订阅传感器 |
| 三 | 3 启动航点巡航 | `./navlab.sh follow` | 等巡航结束、载体停稳 |

巡航结束后先在终端二按 `Ctrl+C`，等录包写盘完成，再关闭仿真。选 **1 → 4 检查录包时间戳**，或运行下列命令。

```bash
./navlab.sh check-bag bags/building_full_south_inverted_h50cm_ascent_noisy_repeat
```

在 `bags/building_full_south_inverted_h50cm_ascent_noisy_repeat/` 确认存在 `metadata.yaml` 和 MCAP。需要做仿真评分时，重点看 IMU、时钟和真值是否覆盖点云的首尾时间及中间各帧。录制原始数据使用本节流程，`mapping --sim` 只创建建图实验。详见[仿真与录包说明](../src/navlab_simulation/README.md)。

## 离线建图

选 **2 建图 → 1 离线建图 → 录包 → 前端 → 后端 → 地图精化 → 点云融合 → 确认配置**。前端估计逐帧位姿，后端优化整段轨迹，HBA 可进一步精化。菜单只显示兼容的组合，不适用的步骤自动跳过。

刚按上一节录制时，直接选刚才填写的包名。以下示例使用[南线旧 04 包](reports/forward_lidar/README.md#南线历史录包)，选 `building_full_south_upright_ascent_noisy` → `pointlio` →「无后端」→「不精化」→「首点保留」。确认配置中应显示归档间隔 10。需要改动时选「2 修改高级参数」，确认后选「1 开始运行」。命令行也可先预览参数，再运行。

```bash
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio --stride 10 --dry-run
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio --stride 10
```

`--dry-run` 只检查路线和输入元数据，不会验证整包时序或编译后端。运行时观察 `paired` 是否持续增加。完成后查看 `data/mapping/<包名>/<时间戳>/run.json` 中的状态和阶段路径。

| 想保留什么 | 选择哪个目录 | 后续用途 |
| --- | --- | --- |
| 初始拼图和里程计轨迹 | `frontend/` | 预览、导出、重新优化。启用归档后还可做离线定位查询 |
| 多帧融合或附加近距过滤的地图 | `fusion/` | 预览、导出，与原图分别查看。重新融合要使用原前端归档 |
| 全局优化结果 | `backend/` | 预览、导出或继续精化 |
| 精化结果 | `hba/` | 预览或导出 |

仅运行过的阶段才有对应结果。若要比较不同阶段，请按同一实验时间戳查找。后端或 HBA 结果与真值时间戳精确匹配时，可在 `evaluation/metrics.csv` 里对比轨迹误差和地图 F1。使用 `./navlab.sh view` 查看最近完成的可预览结果，或用 `./navlab.sh view RUN` 指定阶段目录。

### 点云融合

**新录包**在 **2 → 1** 选择 `pointlio`、`fastlio2` 或 `dlio`，再选「无后端 → 不精化 → 点云融合」。**已有逐帧归档**在 **2 → 3** 选择原始前端目录和「无后端」，选择多帧融合或近距过滤。实时、后端和 HBA 路线不提供这些选项。

| 菜单 | 命令行 | 使用场景 |
| --- | --- | --- |
| 首点保留 | `--fusion first`，默认 | 保留每个体素最先写入的点，作为基础图 |
| 多帧融合 | `--fusion multiframe` | 每帧投一票，选最接近均值的实测点。保留只出现过一次的体素 |
| 多帧融合＋近距过滤 | `--fusion near20` | 实验对照。额外过滤近邻支持更强的远距点，可能误删踏面和细小障碍 |

从录包运行后两种方法时自动使用 `--stride 1`，写入磁盘的逐帧点云和融合所需内存会增加。旧归档必须已经是间隔 1，缺帧时从原包重跑。只改间隔参数无法恢复丢失的帧。

下面换用[北线倒装 0.50 m 上楼包](reports/forward_lidar/README.md#北线录包与参数)。若用刚从菜单录制的南线数据，请把 `bag` 改为自己的包名。

```bash
bag=building_full_north_inverted_h50cm_ascent_noisy
./navlab.sh mapping --bag "$bag" --frontend pointlio --fusion multiframe
./navlab.sh maps runs "$bag" pointlio

# 用上一步列出的原始 frontend 路径替换占位符
archive="data/mapping/$bag/<时间戳>/frontend"
./navlab.sh mapping --archive "$archive" --fusion near20
./navlab.sh maps runs near20
```

新结果写入当次运行的 `fusion/`。在 **4 → 1** 输入 `/multiframe` 或 `/near20`，核对包名和时间戳后预览或导出。原始 `frontend/` 保留。各融合方法均沿用原轨迹，有真值时只评估一次轨迹。对楼梯先检查[踏面和板底](reports/forward_lidar/fusion.md)，不要只凭点云整齐程度或路径有解选择地图。

### PCT 自动分层

**已有完整地图时，直接从 `map.pcd` 开始。** [逐层绕行实验](reports/auto_floors/loops.md)使用 Point-LIO 和 `near20` 离线建图，也可以读取地图库中的 XYZ 点云。采集航点只决定从哪里扫描，后续搜索不读取航点或真值。

1. PCT 从点云生成多层栅格 `grid.npz`。每格记录地面高度、上方高度和通行代价。水平分辨率为 10 cm，垂直切片间隔为 50 cm。高差、坡度、净空和障碍物膨胀共同影响通行代价。
2. NavLab 按机身尺寸排除空间不足的位置，再根据可通行地面的高度峰和连通面积提取楼层，写入 `floors.npz`。一层楼可能跨越多张切片。
3. NavLab 自动选取每层的测试点，调用 PCT 原生 A* 在完整多层栅格上双向搜索，保留楼梯过渡区。通过机身扫掠和相邻高差复核的路径写入 XYZ CSV。

这一步只检查静态地图上的几何通行性。当前 `floors` 命令不接收实时传感器数据，不跟踪移动障碍物，也不向 Gazebo 发布控制指令。

若只有逐帧归档，可先运行 `./navlab.sh mapping --archive "$archive" --fusion near20`，记下终端输出的融合目录。以下命令在有 [PCT 实验环境](reports/auto_floors/README.md#复现)的宿主机执行。需要 NVIDIA GPU、CuPy、SciPy、Pillow 和 Noto Sans CJK。依赖目录默认 `data/navigation/20261230_pct`，可以用 `NAVLAB_PCT_ROOT` 指向包含 `venv/bin/python`、`deps/pct`、`astar.so` 的其他目录。

```bash
fusion="data/mapping/$bag/<时间戳>/fusion"
./navlab.sh floors "$fusion/map.pcd" data/navigation/floor_check/run1
```

将占位路径换成实际路径，输出目录须未创建。查看 `results.json` 中的楼层候选和逐条查询结果，原地图不变。`floors.png` 只画每层最大连通块和邻近点云，未通过机身约束、未观测或不连通的部分均可能留白。可按[截面空白排查方法](reports/auto_floors/coverage.md)逐步核对采集覆盖、融合和通行代价。

### 后端准备

根据需要选择下列命令，已完成准备的环境可以跳过。首次构建 KISS 可能需要联网，GLIM 需要对应 GPU 环境。

| 想运行的路线 | 建图选项 | 首次准备 |
| --- | --- | --- |
| 纯前端 | `--backend none`，可省略 | 不需要额外后端 |
| Point-LIO、FAST-LIO2 或 DLIO 接 RTAB-Map | `--backend rtabmap` | `./navlab.sh prepare-backend rtab` |
| 在支持的路线后精化 | `--refine hba` | `./navlab.sh prepare-backend hba` |
| GLIM 原生全局建图 | `--frontend glim --backend glim` | `./navlab.sh prepare-backend glim_native` |
| KISS-SLAM 原生建图 | `--frontend kiss_icp --backend kiss_slam` | `./navlab.sh prepare-backend kiss_slam` |

`prepare-backend all` 一次准备 RTAB-Map 和 HBA。两种原生路线另行准备。三种 LIO 可直接接 HBA，GLIM 与 KISS-ICP 需要先选各自原生后端。只有 KISS-ICP 前端可以不提供 IMU。

```bash
./navlab.sh prepare-backend all
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio --backend rtabmap --refine hba
```

### 高级参数

| 选项 | 使用时机 | 注意事项 |
| --- | --- | --- |
| `--stride 10` | 每 10 个配对帧保存一帧机体系扫描，原生路线按间隔采样 | 三种 LIO 默认 10，多帧融合固定 1。单独跑 GLIM 或 KISS-ICP 前端默认 0。想做回放时显式设正数 |
| `--voxel 0.05` | 控制累计地图体素边长，单位 m | 默认 5 cm，独立于算法内部降采样 |
| `--frames 200` | 只跑前 200 帧检查链路 | 0 表示全部。限帧结果可能只有部分路线 |
| `--rviz` | 查看图形结果 | 实时模式边跑边看，离线模式结束后查看末阶段 |
| `--no-eval` | 跳过真值评估 | 不会关闭建图。缺少真值时也会自动跳过 |

## 实时建图

选 **2 建图 → 2 实时建图**，选择录包回放或 Gazebo 巡航，再选前端。下面两条命令任选一条。

```bash
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --mode realtime --frontend pointlio --rviz
./navlab.sh mapping --sim --frontend pointlio --rviz
```

实时模式只跑前端和拼图。需要稍后重新优化时，请选择 `fastlio2`、`pointlio` 或 `dlio` 并将归档间隔设为正数。Gazebo 巡航会自行启动仿真及巡航脚本，不要再给同一平台启动另一套速度指令源。

## 重新优化

选 **2 建图 → 3 复用前端归档 → LIO 前端归档 → 后端与精化**。如需只重做点云融合，见[点云融合](#点云融合)。输入目录里需要有 `run.json`、`frontend.tum`、`clouds/`。仅有累计地图 `map.pcd` 无法恢复逐帧观测。

```bash
./navlab.sh maps runs building_full_03 pointlio
archive=data/mapping/building_full_03/20261227_083143_812205/frontend
./navlab.sh mapping --archive "$archive" --backend rtabmap --dry-run
./navlab.sh mapping --archive "$archive" --backend rtabmap
```

这里沿用原前端。新采样间隔必须是原归档间隔的正整数倍。HBA 至少需要 55 对有效位姿和扫描。新实验可能通过相对链接引用旧归档，清理数据前先检查引用关系。

## 地图管理

1. 选 **4 地图管理 → 1 建图结果**，输入 `/pointlio` 加本次建图的包名，例如 `/pointlio building_full_south_upright_ascent_noisy`。早期归档按旧名 `/pointlio building_full_04` 搜索，注意排除短包。核对时间戳和阶段目录。先用 RViz 查看，关闭后重新打开菜单，回到同一条结果选「导出为定位地图」。
2. 输入地图名，如 `building_full`。首版为 `v001`，同名再次导出会新增版本。限帧或中断保存的仿真结果需输入 `yes` 确认。记下导出时显示的版本号，替换下方示例中的 `v001`。
3. 选 **4 → 2 地图库**，核对版本、来源和点数，选择校验或 RViz 查看。复现实验时写全版本号，仅写名称会读取最新版本。

```bash
./navlab.sh maps runs pointlio building_full_south_upright_ascent_noisy
./navlab.sh maps list
./navlab.sh maps info building_full/v001
./navlab.sh maps check building_full/v001
./navlab.sh maps view building_full/v001
```

命令行导出用 `./navlab.sh maps export RUN NAME`。把 `RUN` 换成 `maps runs` 列出的阶段目录，例如以 `/frontend` 结尾的路径，`NAME` 换成地图名。只有明确需要部分路线时才加 `--allow-partial`。

导出结果位于 `maps/<地图名>/<版本>/`，包含 `map.pcd`、轨迹和 `run.json`。整版保留即可供在线定位加载。离线评分另需建图来源目录中的真值。楼层和导航栅格仍是预留字段。

## 批量评估

选 **3 批量实验与评估 → 1 五路线批量评估**，选择带点云、IMU 和真值的 MCAP，填写共同帧间隔与帧数，确认时输入 `y`。五条路线会依次运行，生成 18 组建图结果。只想对比定位算法时用 **5 → 2**。

```bash
# 首次准备五条路线
./navlab.sh prepare-backend all
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam

# 执行批量评估
./navlab.sh benchmark bags/building_full_south_upright_ascent_noisy --stride 10
```

等终端打印 `index.html` 路径。结果在 `data/benchmarks/<批次>/reports/<报告时间>/`。需要重新生成报告时选 **3 → 2**，或运行 `./navlab.sh report BATCH`，其中 `BATCH` 是含 `benchmark.json` 的批次目录。详见[离线后端设计](backend_design.md)。

## 常见问题

| 现象 | 先查哪里 |
| --- | --- |
| 宿主机打开菜单正常，开始任务时报容器错误 | 用 `docker ps -a` 确认 `lidar-simulation` 已创建并运行，容器内 `/workspace` 指向当前仓库 |
| 更改源码后行为没变 | 给会触发工作区构建的命令加 `NAVLAB_REBUILD=1`，例如 `NAVLAB_REBUILD=1 ./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio` |
| 找不到后端或构建缺库 | 检查[第三方源码](../src/third_party/README.md)，用对应的 `prepare-backend` 目标准备依赖 |
| HBA 提示采样不足 | 减小采样间隔或增加输入帧数。已经稀疏归档的扫描无法靠减小间隔补回，需要从原包重新归档 |
| 实时回放播完后终端仍在等待 | 看到保存完成后关闭 RViz |
| 出现 `bbs_timeout` 或 `bbs_no_match` | 首次搜索未通过时不发位姿和 TF，会重试。检查地图覆盖和重力方向，必要时复制 [bbs.yaml](../src/navlab_localization/config/bbs.yaml) 调整 `timeout_ms`，在线传 `-p bbs_config:=路径`，离线传 `--bbs-config 路径` |
| 定位器就绪后一直没有输出 | 检查两端域号和同戳输入。容器终端用 `ros2 topic hz /lio/odom` 和 `ros2 topic hz /lio/cloud_body` 检查，再看 `/localization/status` |
| 多个实验互相串话题 | 同一组根脚本终端设置相同的 `export NAVLAB_DOMAIN_ID=177`，其他组换域。直接运行 ROS 命令时设置对应的 `export ROS_DOMAIN_ID=177` |
| 找不到某次结果 | `bags/` 保存原始录包，`data/` 保存实验，`maps/` 保存版本化地图。查看建图实验的 `run.json` 和 `logs/frontend.log` |

## 命令速查

```bash
./navlab.sh --help
./navlab.sh mapping --help
./navlab.sh maps --help
./navlab.sh localize --help
```

直接启动独立前端可用 `./navlab.sh pointlio source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=true`，参数沿用 ROS launch 的 `名称:=值` 写法，结果写入 `data/pointlio/`。独立后端使用 `./navlab.sh backend INPUT`，按[后端说明](backend_design.md)提供归档和选项。日常单路线实验优先用 `mapping`，可以在一个实验目录中保留各阶段结果。
