<h1 align="center">
  <img src="docs/images/navlab.svg" alt="NavLab" width="288">
</h1>

<p align="center">
  <a href="README.md">English</a> · <strong>简体中文</strong>
</p>

NavLab 是面向四足机器人的 **ROS 2 三维激光雷达导航开发与评估平台**。用同一份 Gazebo 录包对比五种 SLAM 方案，导出三维地图，再用另一次采集的数据验证定位精度。当前规划实验使用已建好的静态地图。

[英文文档](docs/en/README.md) · [快速开始](#快速开始) · [复现建筑录包](#复现建筑录包) · [五条路线对比](#五条路线如何比较) · [定位与规划](#从建图到导航) · [文档导航](docs/README.md) · [实验报告](docs/reports/README.md) · [致谢与来源](#致谢与来源)

[![Point-LIO 在 BuildingFull 场景中的三维点云地图，白线从室外绕过立柱，进入楼内并逐层上升](docs/images/pointlio_map_04.png)](docs/reports/backend_04/README.md#地图效果)

*从室外到四楼，采集路线全长 226.12 m。白线为 Point-LIO 估计轨迹，点云按高度着色。图中使用复测时选取的 275 帧，未接后端优化。*

## 从建图到导航

| 工作模式 | 现在能做什么 | 验证范围 |
| --- | --- | --- |
| A · 仿真采集 | 用[十一组预设](docs/recording.md)切换路线、雷达安装角和高度，录制并核验点云、IMU 和真值 | 航点巡航依赖仿真真值，自主探索与局部避障待接入 |
| B · 离线建图 | 回放录包，比较前端、[后端优化](docs/backend_design.md)或[点云融合](docs/workflows.md#点云融合)，导出版本化三维地图 | [五条路线复测](#五条路线如何比较)同时检查轨迹误差和地图重合度 |
| C · 先验地图定位 | 加载地图，接收前端位姿和单帧点云，做 [3D-BBS 全局初始化与 GICP 跟踪](docs/localization_interfaces.md) | 支持在线定位和离线评分，跟踪丢失后尚不能自动寻回 |

**定位效果**　在 BuildingFull 的 [35 个静止起始位姿](docs/reports/bbs_initialization/README.md#接入后的冷启动)上，默认配置有 32 次定位通过、3 次超时，未观察到误接受。另用同一路线的两次录包分别建图和查询，[GICP 接受了全部 275 次更新](docs/reports/bbs_initialization/README.md#持续定位与接口回归)，三维位置 RMSE 为 6.41 cm。

**导航进度**　[Nav2 单层实验](docs/reports/navigation_04/README.md)从定位回放中取出一个起点，在静态栅格上规划出通往入口的路径。[PCT 自动分层](docs/reports/auto_floors/README.md)在北线逐层绕行地图上识别出四个候选楼层，找到一楼和四楼之间的双向路径。[地面分割](docs/reports/ground_segmentation/README.md)与[标签校验](src/navlab_perception/README.md)仍是独立实验。两项规划实验输出静态路径。[闭环脚本](docs/workflows.md#闭环导航实验)在室外和跨层场景默认使用路径平滑、净空复核和 MPPI 全向控制。[跨层跟踪实验](docs/reports/tower/README.md)用实时定位驱动自由载体沿已有路径从室外到四楼主厅，升降由速度指令模拟。[搜索与控制对照](docs/reports/search/README.md)比较 A* 和 Dijkstra 原始路径，并在跨层路线分段接入平滑和 MPPI。[楼梯机身复核](docs/body_geometry.md)用假设圆柱对比局部雷达观测与楼体网格，仿真载体没有实体躯干。另一个[平地闭环实验](docs/reports/avoidance/README.md)用实时雷达发现临时加入的箱子，重新规划并驱动仿真载体绕行，终点误差 6.6 cm。[控制器对照实验](docs/reports/mppi/README.md)进一步比较路径平滑、MPPI 全向控制与旋转惩罚。

[下位机运动接口](docs/platform_interface.md)可在 Gazebo 中独立测试前进、横移、转向和断流制动，回传执行速度与命令状态。当前仿真使用六自由度传感器载体，尚未验证四足机器人的步态、爬楼或实机导航能力。

[脚本操作手册](docs/workflows.md) · [系统架构](docs/architecture.md) · [模块输入输出](docs/module_io.md) · [独立实验](experiments/README.md) · [命名约定](docs/development.md)

## 快速开始

菜单和命令行提示默认跟随系统语言。用 `./navlab.sh --lang zh` 打开中文菜单，或执行 `export NAVLAB_LANG=zh` 让当前终端后续命令都显示中文提示。

想复现报告中的建筑录包，请先看[场景准备和十一组录包预设](docs/recording.md)。只体验建图与定位流程，可以用两份小型合成录包走完下图。已有 Gazebo 录包时，直接看[如何换成自己的数据](#换成自己的数据)。只想看建筑场景的结果，可以下载[交互报告](docs/reports/backend_04/source_run/index.html)在浏览器中打开。

```mermaid
flowchart LR
    A["建图包 · 沿 X 移动"] --> B["Point-LIO 拼图"]
    B --> C["导出三维地图 v001"]
    D["查询包 · 沿 Y 移动"] --> E["Point-LIO 位姿和单帧点云"]
    C --> F["3D-BBS 初始化 + GICP 跟踪"]
    E --> F
    F --> G["定位轨迹与误差"]
```

### 1. 准备开发容器和源码

宿主机需要 Git、Docker、NVIDIA GPU 容器支持、X11 和 VS Code 的 Dev Containers 扩展。默认[开发容器](.devcontainer/devcontainer.json)使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。先在宿主机执行以下命令。已有仓库可跳过克隆。

```bash
git clone https://github.com/ChineseLJH/NavLab.git
cd NavLab
mkdir -p ~/Datasets
code .
```

在 VS Code 执行 **Dev Containers: Reopen in Container**。旧版容器升级用 **Rebuild Container**，详见[环境说明](docs/workflows.md#开发环境与测试)。在容器的 Bash 终端恢复[固定版本的源码](src/third_party/README.md)，首次构建需要联网。

```bash
cd /workspace
vcs import src/third_party --skip-existing < src/third_party/third_party.repos
git -C src/third_party/FAST_LIO_ROS2 submodule update --init --recursive
./navlab.sh test
```

### 2. 生成两份录包

下面三步在**同一个容器终端**依次执行。先停止同一 ROS 域的其他仿真和回放任务。[生成脚本](src/navlab_bringup/scripts/synthetic_bags.py)在三个互相垂直的平面前模拟两次不同方向的平移。两包合计约 3.4 MiB，无需下载建筑模型或启动 Gazebo。

```bash
source /opt/ros/jazzy/setup.bash
demo=demo_$(date +%Y%m%d_%H%M%S)
python3 src/navlab_bringup/scripts/synthetic_bags.py "$demo"
./navlab.sh check-bag "bags/${demo}_map"
./navlab.sh check-bag "bags/${demo}_query"
```

每包有 16 帧点云。时钟、IMU 和真值的 `exact scan stamps` 都应显示 `16/16`。重新体验时从这一步开始，生成新的名称。

### 3. 用第一包建图并导出

```bash
./navlab.sh mapping --bag "${demo}_map" --frontend pointlio --stride 1
./navlab.sh maps export "data/mapping/${demo}_map"/*/frontend "$demo"
./navlab.sh maps check "$demo/v001"
```

看到「校验通过」后，地图位于 `maps/$demo/v001/map.pcd`。想看点云可运行 `./navlab.sh maps view "$demo/v001"`，关闭 RViz 后继续。保留建图实验目录，最后评分还要读取其中的真值。

### 4. 用第二包在地图上定位

第二次运行 Point-LIO 是为了取得查询轨迹和同戳单帧点云。`--stride 1` 保存每个配对帧。定位器始终加载第 3 步导出的地图。

```bash
./navlab.sh mapping --bag "${demo}_query" --frontend pointlio --stride 1
./navlab.sh localize --replay "$demo/v001" "data/mapping/${demo}_query"/*/frontend \
  "data/localization/$demo" --methods gicp --stride 1
```

**怎样确认跑通了？** 在 `data/localization/$demo/` 打开 `results.json` 查看 `updates` 和 `results.gicp.accepted`，打开 `gicp.tum` 查看地图系轨迹。本例首帧用于初始化，实测 15 次更新全部通过。若显示 `uninitialized`，请看 `gicp.jsonl` 中逐帧的失败原因。合成数据只用于检查流程，建筑场景的表现见[定位实测](docs/reports/bbs_initialization/README.md)。

## 复现建筑录包

BuildingFull 使用 [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) 的[开源 Gazebo 仿真地图](#开源仿真地图)，从室外圆柱和拱门区一直延伸到四楼。

准备好上面的开发容器后，在**宿主机**的 NavLab 根目录执行。第一次先跑南线室外短包，自动完成仿真、录制、巡航和核验。需要 GPU 渲染，容器保持运行。

```bash
./navlab.sh prepare-scene --download
./navlab.sh record-preset --list
./navlab.sh record-preset south_short
```

用 **1 仿真与数据采集 → 5 按预设自动录包** 也能选择同一批配置。复现[楼梯融合对照](docs/reports/forward_lidar/fusion.md)可运行 `./navlab.sh record-preset north_inverted_50 south_upright_70`。两份完整包合计约 14 GiB。核验成功后复制终端打印的 Point-LIO 建图命令。同名包自动另存，重新采集的帧数和噪声会变化。

[本地模型放置、只读挂载、预设对照和检查方法](docs/recording.md) · [原始包与历史报告对应关系](docs/reports/forward_lidar/README.md#录包命名)

## 换成自己的数据

运行 `./navlab.sh` 打开菜单，按 **1 采集 → 2 建图 → 4 地图管理 → 5 先验地图定位** 操作。第 3 项用于批量评估，可单独运行。仓库不附带 BuildingFull 模型或原始录包。

| 步骤 | 怎么做 | 完成标志 |
| --- | --- | --- |
| 采集 | 默认[南线上楼，倒装 180°，离地 0.50 m](docs/workflows.md#采集录包)。按[场景要求](src/navlab_simulation/README.md#启动)准备模型。在三个终端依次运行 `./navlab.sh simulation imu_profile:=noisy`、`./navlab.sh record building_map`、`./navlab.sh follow` | 停稳后先结束录包，再关闭仿真。[检查录包](docs/workflows.md#采集录包)后，重启场景，以 `building_query` 另录一次 |
| 建图 | **2 → 1** 选 `building_map`、Point-LIO、无后端、不精化、首点保留 | 终端打印可导出的 `frontend/` 路径 |
| 导出 | **4 → 1** 按包名和时间戳选择刚才的结果，导出为 `building` | 在地图库中校验刚导出的版本 |
| 复测 | **2 → 1** 处理 `building_query`，保留归档间隔 10。再选 **5 → 2**，配对地图版本和查询归档，选 GICP、3D-BBS | 查看[定位轨迹、误差和诊断](docs/workflows.md#离线复测) |

两包需要同一场景的同步点云、IMU 和评分真值。尽量改变第二次的路线，避免用建图数据自测。示例中的 `*` 适用于新包名下仅有一次建图的情况。已有多个结果时，用 `./navlab.sh maps runs pointlio` 选定完整路径。

<details>
<summary>更多命令 · 实时建图、在线定位、后端优化和五路线批量评估</summary>

[实时建图](docs/workflows.md#实时建图)可直接从 Gazebo 启动。做[在线定位](docs/workflows.md#在线定位)时，先启动定位器，再在同域另一终端提供前端数据。下面假设已导出 `building/v001`。

```bash
# 单独体验实时建图，结束后关闭仿真再做定位
./navlab.sh mapping --sim --frontend pointlio --rviz

# 在线定位 · 终端一
./navlab.sh localize --ros-args -p map_id:=building/v001
# 终端二，等定位器 ready 后执行
./navlab.sh mapping --bag building_query --mode realtime --frontend pointlio --rviz
```

完整建筑录包可按需接入 [RTAB-Map 和 HBA](docs/workflows.md#后端准备)。先预览配置，首次使用时准备依赖。多阶段轨迹与真值时间戳精确匹配时，实验目录会生成 `evaluation/metrics.csv`。

```bash
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba --dry-run
./navlab.sh prepare-backend all
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba
```

要[批量比较五条路线](docs/backend_design.md#一次运行五条路线)，在上一步基础上再准备 GLIM GPU 和 KISS-SLAM。报告保存在 `data/benchmarks/<批次>/reports/`。短合成包不满足 HBA 的关键帧数量要求。

```bash
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark bags/building_map
```

</details>

## 五条路线如何比较

在[南线水平正装 0.70 m 的旧 04 包](docs/reports/forward_lidar/README.md#南线历史录包)（`building_full_south_upright_ascent_noisy`）上，五条路线分别处理同一份 rosbag 的 2,753 帧点云。[前端对比](docs/mapping_experiments.md#五个前端的整包测试)使用 2,743 个共同位姿评估轨迹，逐帧统计耗时。[后端复测](docs/reports/backend_04/README.md#统一批量入口复测)单独运行五条路线，从共同时间戳中每 10 帧选一帧，用相同的 275 帧重建地图、计算误差，共 18 组结果。

| 路线 | 建图后端 | 可选的 HBA 精化 |
| --- | --- | --- |
| FAST-LIO2、Point-LIO、DLIO | 统一接入 RTAB-Map | 直接精化前端轨迹，或精化后端轨迹 |
| GLIM | 原生 GPU 全局建图 | 精化全局优化后的轨迹 |
| KISS-ICP / KISS-SLAM | KISS-SLAM 原生图优化 | 精化图优化后的轨迹 |

<details>
<summary>展开查看 18 组复测结果 · 轨迹误差与地图重合度</summary>

每格依次为 **三维位置 RMSE（cm，越低越好） / 全图 F1（%，越高越好）**。横线表示未测试该组合。

| 路线 | 前端 | 接后端 | 前端直接接 HBA | 后端再接 HBA |
| --- | ---: | ---: | ---: | ---: |
| Point-LIO | 6.66 / 99.28 | 6.66 / 99.28 | 11.64 / 92.25 | 11.81 / 91.40 |
| FAST-LIO2 | 13.52 / 94.49 | 13.52 / 94.49 | 10.83 / 92.60 | 11.60 / 91.69 |
| DLIO | 14.25 / 78.60 | 14.25 / 78.60 | 12.29 / 87.44 | 12.35 / 87.99 |
| GLIM | 6.11 / 97.04 | 8.07 / 93.66 | — | 12.04 / 88.82 |
| KISS-SLAM | 178.51 / 55.91 | 178.51 / 55.91 | — | 172.14 / 51.04 |

本轮三条 RTAB-Map 路线均未形成闭合边。GLIM 的位置误差在首次横评中下降，复测中上升。KISS-SLAM 只生成了一张子地图，未接受回环。两轮实验的差异见[后端报告](docs/reports/backend_04/README.md)，复测原始指标见 [CSV](docs/reports/backend_04/source_run/metrics.csv)。

</details>

**轨迹误差更小，地图就更准吗？** 在这次[复测](docs/reports/backend_04/source_run/metrics.csv)中，FAST-LIO2 直接接入 HBA 后，位置 RMSE 从 13.52 cm 降至 10.83 cm，地图 F1 却从 94.49% 降至 92.60%。可以结合[楼层切片](docs/reports/backend_04/README.md#地图效果)检查墙面和楼梯边缘的重影。

地图 F1 衡量估计地图与真值位姿拼图在 10 cm 阈值下的重合程度。真值只用于仿真巡航和独立评估，不输入里程计或建图算法。以上结果来自单条仿真路线，各算法在其他场景的表现仍需验证。

**离线查看**　在 GitHub 打开[复测交互报告](docs/reports/backend_04/source_run/index.html)或[首次横评](docs/reports/backend_04/index.html)，点击 **Download raw file**，再用浏览器打开下载的 HTML。可切换楼层、拖动时间轴对比两组轨迹，也可直接查看[逐帧误差 CSV](docs/reports/backend_04/source_run/errors.csv)。无需安装 ROS 2。

## 导航实验

[北线逐层绕行](docs/reports/auto_floors/loops.md)的 8 次离线查询均有解。第三段楼梯的 10 个参考区中，上下行仍各有 6 个参考区的路径高度误差超过 10 cm。

### 楼梯上有路径就能落脚吗

<details>
<summary>南线案例 · 从规划路径的高度追溯到雷达回波</summary>

只看路径还不够。在[南线水平正装 0.70 m 的 04 录包](docs/reports/forward_lidar/fusion.md)上，三种拼图方式的全图 F1 都超过 99%，PCT 都能在三楼和四楼之间双向找到路径。在多帧融合图上[抽查 100 处路径高度](docs/reports/forward_lidar/fusion.md#八路径实际取了哪一层)，发现 **86 处取自楼梯板底面**，其余 14 处也未确认取自本级踏面。

[![三楼至四楼第三级台阶的点云剖面。蓝色为踏面，橙色为板底。用估计位姿拼图后两层上下颠倒，近距过滤又删去了大部分踏面点。](docs/reports/forward_lidar/fusion_layers.png)](docs/reports/forward_lidar/fusion.md#七换到水平安装再验一次)

以图中的第三级为例，雷达先从下方扫到板底，约 52 秒后从上方扫到踏面。用 Point-LIO 估计的位姿拼图后，板底反而高于踏面。再加近距过滤，图中确认来自踏面的代表点从 **254 个降到 9 个**。复查时可保留默认的首点图作为基线，用同一份逐帧归档[对比多帧融合与近距过滤](docs/workflows.md#点云融合)。

还要检查机身净空。[04 地图的前两段楼梯未连通](docs/reports/traversability_04/README.md)。在另一张[北线竖装 0.70 m 上楼图](docs/reports/forward_lidar/body.md#验证)上，机身模型顶部离地 0.70 m 时，三段楼梯上、下行共 6 次搜索全部有解。把模型顶部升至 0.92 m 后，6 次搜索全部无解。

</details>

## 致谢与来源

### 开源仿真地图

感谢 [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) 开源 Gazebo 仿真地图。室外的 30 根圆柱、3 道拱门、围墙和隔板，以及室内多层建筑和楼梯，均来自该项目。NavLab 使用固定版本 [`44eddc6`](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup) 的 [Building.sdf](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf)、[楼体模型](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building/model.sdf) 和 [Building.dae 网格](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building.dae)。

NavLab 将原场地封装为 `BuildingFull`，接入雷达、IMU、航点巡航和录包流程。报告中的 PCD 点云地图由建图算法处理仿真录包生成。详见[原始文件、许可说明与本地安装](docs/recording.md#开源仿真地图来源)。

### 开源算法与工具

感谢 [ROS 2](https://github.com/ros2/ros2)、[Gazebo](https://github.com/gazebosim/gz-sim)、[ros_gz](https://github.com/gazebosim/ros_gz) 和以下开源项目的作者与维护者。

| 用途 | 上游项目和实际使用的移植版 |
| --- | --- |
| 里程计与建图 | [Point-LIO](https://github.com/hku-mars/Point-LIO) 和 [dfloreaa ROS 2 移植](https://github.com/dfloreaa/point_lio_ros2)、[FAST-LIO](https://github.com/hku-mars/FAST_LIO) 和 [Ericsii ROS 2 移植](https://github.com/Ericsii/FAST_LIO_ROS2)、[DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry)、[KISS-ICP](https://github.com/PRBonn/kiss-icp)、[GLIM](https://github.com/koide3/glim) |
| 优化与完整建图系统 | [RTAB-Map](https://github.com/introlab/rtabmap)、[HBA](https://github.com/hku-mars/HBA)、[KISS-SLAM](https://github.com/PRBonn/kiss-slam)、GLIM Global Mapping |
| 全局定位和配准 | [3D-BBS](https://github.com/KOKIAOKI/3d_bbs)、[small_gicp](https://github.com/koide3/small_gicp)、[ndt_omp](https://github.com/koide3/ndt_omp) |
| 独立实验 | [Scan Context](https://github.com/gisbi-kim/scancontext)（仅[外部对照](docs/reports/bbs_initialization/comparison/README.md)）、[PCL](https://github.com/PointCloudLibrary/pcl)、[Patchwork++](https://github.com/url-kaist/patchwork-plusplus)、[CSF](https://github.com/jianboqi/CSF)、[staircase_autonomy](https://github.com/Prassi07/staircase_autonomy)、[Nav2](https://github.com/ros-navigation/navigation2)、[PCT Planner](https://github.com/byangw/PCT_planner)、[DFKI traversability_generator3d](https://github.com/dfki-ric/traversability_generator3d) |

[第三方接入说明](src/third_party/README.md)列出驱动、可选组件和实验范围。版本见[工作区源码清单](src/third_party/third_party.repos)、[通行性实验清单](experiments/traversability/sources.repos)和[分割实验依赖](experiments/ground_segmentation/requirements.txt)。各上游项目保留各自的版权和许可声明。

[架构与模块职责](docs/architecture.md) · [场景与采集笔记](docs/simulation_notes.md) · [地图记录](src/navlab_mapping/README.md) · [评估方法](src/navlab_evaluation/README.md) · [GPL-2.0](LICENSE)
