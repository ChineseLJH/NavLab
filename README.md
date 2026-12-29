<h1 align="center">
  <img src="docs/images/navlab.svg" alt="NavLab" width="288">
</h1>

NavLab 是面向四足机器人导航的 **ROS 2 三维激光雷达建图、定位与评估平台**。用 Gazebo 采集一次点云和 IMU 数据，就能在同一份 rosbag 上运行五条 SLAM 路线，对比轨迹漂移、楼层重影和逐帧耗时。

[快速开始](#快速开始) · [文档导航](docs/README.md) · [脚本操作手册](docs/workflows.md) · [系统架构](docs/architecture.md) · [模块接口](docs/module_io.md) · [实验报告](docs/reports/README.md) · [命名约定](docs/development.md)

[![Point-LIO 在 BuildingFull 场景中的三维点云地图，白线从室外绕过立柱，进入楼内并逐层上升](docs/images/pointlio_map_04.png)](docs/reports/backend_04/README.md#地图效果)

*从室外到四楼，采集路线全长 226.12 m。白线为 Point-LIO 估计轨迹，点云按高度着色。图中使用复测时选取的 275 帧，未接后端优化。*

## 快速开始

第一次运行可以用两份小型合成录包走完下图。已有 Gazebo 录包时，直接看[如何换成自己的数据](#换成自己的数据)。只想看建筑场景的结果，可以下载[交互报告](docs/reports/backend_04/source_run/index.html)在浏览器中打开。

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

## 换成自己的数据

运行 `./navlab.sh` 打开菜单，按 **1 采集 → 2 建图 → 4 地图管理 → 5 先验地图定位** 操作。第 3 项用于批量评估，可单独运行。仓库不附带 BuildingFull 模型或原始录包。

| 步骤 | 怎么做 | 完成标志 |
| --- | --- | --- |
| 采集 | 按[场景要求](src/navlab_simulation/README.md#启动)准备模型。在三个终端依次运行 `./navlab.sh simulation imu_profile:=noisy`、`./navlab.sh record building_map`、`./navlab.sh follow` | 停稳后先结束录包，再关闭仿真。[检查录包](docs/workflows.md#采集录包)后，重启场景，以 `building_query` 另录一次 |
| 建图 | **2 → 1** 选 `building_map`、Point-LIO、无后端、不精化 | 终端打印可导出的 `frontend/` 路径 |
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

在 `building_full_04` 实验中，五条路线分别处理同一份 rosbag 的 2,753 帧点云。[前端对比](docs/mapping_experiments.md#五个前端的整包测试)使用 2,743 个共同位姿评估轨迹，逐帧统计耗时。[后端复测](docs/reports/backend_04/README.md#统一批量入口复测)单独运行五条路线，从共同时间戳中每 10 帧选一帧，用相同的 275 帧重建地图、计算误差，共 18 组结果。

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

## 从建图到导航

| 工作模式 | 当前进度 |
| --- | --- |
| A · 未知环境避障与采集 | 已支持仿真航点巡航和录包。自主避障与探索待接入。 |
| B · 离线建图 | 已支持前端回放、点云拼接、后端优化、批量评估和三维定位地图版本管理。 |
| C · 已知环境导航 | 已接入[3D-BBS 全局初始化与三维地图定位](docs/localization_interfaces.md)。[Nav2 单层全局规划](docs/reports/navigation_04/README.md)已通过独立静态测试。在线规划与局部避障待接入，跟踪丢失后自动寻回暂缓。 |

[感知包](src/navlab_perception/README.md)读取完整地图和[离线地面标签](docs/reports/ground_segmentation/README.md)，提取坡度、粗糙度、高差与楼梯候选。[多层地形分析](docs/reports/terrain_04/automatic/README.md)尚未接入在线导航。

工程模块在 [src/](src/)，独立实验、配置和复现入口见 [experiments/](experiments/README.md)，测量结果与图表保存在 [docs/reports/](docs/reports/)。

当前仿真使用六自由度传感器载体，尚未验证四足机器人的步态、爬楼或实机导航能力。

[架构与模块职责](docs/architecture.md) · [场景与采集笔记](docs/simulation_notes.md) · [地图记录](src/navlab_mapping/README.md) · [评估方法](src/navlab_evaluation/README.md) · [GPL-2.0](LICENSE)
