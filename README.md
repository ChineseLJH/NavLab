<h1 align="center">
  <img src="docs/images/navlab.svg" alt="NavLab" width="288">
</h1>

NavLab 是面向四足机器人导航的 **ROS 2 三维激光雷达建图、定位与评估平台**。用 Gazebo 采集一次点云和 IMU 数据，就能在同一份 rosbag 上运行五条 SLAM 路线，对比轨迹漂移、楼层重影和逐帧耗时。

[快速开始](#快速开始) · [文档导航](docs/README.md) · [脚本操作手册](docs/workflows.md) · [系统架构](docs/architecture.md) · [模块接口](docs/module_io.md) · [实验报告](docs/reports/README.md) · [命名约定](docs/development.md)

[![Point-LIO 在 BuildingFull 场景中的三维点云地图，白线从室外绕过立柱，进入楼内并逐层上升](docs/images/pointlio_map_04.png)](docs/reports/backend_04/README.md#地图效果)

*从室外到四楼，采集路线全长 226.12 m。白线为 Point-LIO 估计轨迹，点云按高度着色。图中使用复测时选取的 275 帧，未接后端优化。*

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

## 快速开始

### 1. 准备开发容器和源码

默认[开发容器](.devcontainer/devcontainer.json)使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。宿主机需要 Docker、NVIDIA GPU 容器支持、X11 和可挂载的 `~/Datasets` 目录。

用 VS Code Dev Containers 打开仓库，在容器的 `/workspace` 下用 `vcstool` 恢复[固定版本的上游源码](src/third_party/README.md)。首次运行建图命令时会自动构建工作区。

```bash
vcs import src/third_party < src/third_party/third_party.repos
git -C src/third_party/FAST_LIO_ROS2 submodule update --init --recursive
```

日常开发使用普通用户 `ubuntu`，ROS 域默认为 168。旧版容器需要在 VS Code 里执行 **Dev Containers: Rebuild Container** 才会采用新配置。[环境与测试说明](docs/workflows.md#开发环境与测试)包含升级注意事项。在仓库根目录运行 `./navlab.sh test` 进行增量构建和单元测试，无需录包或地图。

### 2. 运行一次建图

仓库不含原始 rosbag 和 BuildingFull 场景资源。保持 `lidar-simulation` 容器运行，在仓库根目录按手头的数据选择一种方式。

运行 `./navlab.sh`，选择 **2 建图 → 1 离线建图 → 数据包 → 前端 → 后端 → 地图精化**。菜单按前端列出可用组合，确认前可修改体素、采样间隔、帧数、RViz 和真值评估。菜单和命令行共用[同一套配置检查与执行流程](src/navlab_bringup/README.md#建图入口与模式切换)。

```bash
# 用本地 MCAP 包预览配置，不启动 ROS
./navlab.sh mapping --bag building_full_04 --frontend pointlio --backend rtabmap --refine hba --dry-run

# 首次使用 RTAB-Map 和 HBA 时准备依赖，再执行整条路线
./navlab.sh prepare-backend all
./navlab.sh mapping --bag building_full_04 --frontend pointlio --backend rtabmap --refine hba

# 也可以只运行前端，或从 Gazebo 实时建图
./navlab.sh mapping --bag building_full_04 --frontend pointlio
./navlab.sh mapping --sim --frontend pointlio --rviz
```

结果在 `data/mapping/<数据集>/<时间戳>/`，可分别查看 `frontend/`、`backend/` 和 `hba/` 中的地图。具备同步真值的多阶段路线会生成 `evaluation/metrics.csv`。实时建图只运行前端，可从已归档的 LIO 结果重新优化。原有的前端、后端和批量实验命令保留。

### 3. 保存一版三维定位地图

运行 `./navlab.sh`，选择「地图管理 → 建图结果」，输入 `/pointlio building_full` 筛选，按编号选定结果，选择「导出为定位地图」并输入地图名。回到「地图库」可查看和校验各版本。也可以直接使用命令行，下面以地图名 `building_full` 为例。

```bash
./navlab.sh maps runs pointlio building_full
./navlab.sh maps export "data/mapping/building_full_04/<时间戳>/frontend" building_full  # 替换为上一步列出的实际路径
./navlab.sh maps
./navlab.sh maps info building_full
./navlab.sh maps check building_full/v001
./navlab.sh maps view building_full/v001
```

同名再次导出会新增版本。定位使用 `maps/building_full/v001/map.pcd`，来源和坐标系见同目录的 `run.json`。当前仅导出三维地图，[楼层和导航栅格接口](src/navlab_mapping/README.md#三维定位地图库)预留。

### 4. 在先验地图上定位

运行 `./navlab.sh`，选择「5. 先验地图定位」。已有工作区如缺少新库，在容器根目录执行 `vcs import src/third_party --skip-existing < src/third_party/third_party.repos`。

- **在线定位**。选择地图版本后，默认用 3D-BBS 搜索单帧初始位姿，再用 GICP 精配准和跟踪。可用 `./navlab.sh localize --ros-args -p map_id:=building_full/v001` 直接启动。传入 `initial_map_odom` 可跳过搜索。另一个终端需要在相同 ROS 域提供 `/lio/odom` 和 `/lio/cloud_body`。仅当两个坐标系的原点、朝向一致时选择单位变换。
- **离线复测**。选择一版地图和独立前端归档，运行单个算法或同时选择三种算法依次对比。结果保存在 `data/localization/<时间戳>/`。

[输入输出与命令示例](docs/localization_interfaces.md#6-构建与运行) · [全局初始化实测](docs/reports/bbs_initialization/README.md) · [3D-BBS 与 Scan Context 对照](docs/reports/bbs_initialization/comparison/README.md) · [已知初值实测](docs/reports/localization_03/README.md)

### 5. 批量评估

按[录包步骤](docs/mapping_experiments.md#测试包如何采集)采集包含真值的仿真包。下面使用复录示例的目录名。前三条命令用于首次准备 RTAB-Map、HBA、GLIM GPU 和 KISS-SLAM，首次构建需要联网。

```bash
./navlab.sh prepare-backend all
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark bags/building_full_04_repeat
```

在 `data/benchmarks/<批次>/reports/` 查看交互报告、轨迹曲线、点云切片和 CSV。需要单独运行后端或重新生成报告时，参见[批量评估与输出目录](docs/backend_design.md#一次运行五条路线)。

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
