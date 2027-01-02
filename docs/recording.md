# 在本地复现 BuildingFull 录包

[项目首页](../README.zh-CN.md) · [历史包名和帧数](reports/forward_lidar/README.md#录包命名) · [采集与建图操作](workflows.md#采集录包) · [场景与算法致谢](../README.zh-CN.md#致谢与来源)

第一次建议先录 `south_short` 检查环境。复查[楼梯点云](reports/forward_lidar/fusion.md)用 `north_inverted_50` 和 `south_upright_70`。已有原始 MCAP 时可跳到[用录包建图](#用录包建图)，无需安装场景。

## 开源仿真地图来源

BuildingFull 基于 [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) 公开的 Gazebo 场景。复现使用提交 [`44eddc6646213f04181811cee406d270eb66e92f`](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup)。

| 上游文件 | 在 NavLab 中的用途 |
| --- | --- |
| [worlds/Building.sdf](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf) | 保留地面、围墙、隔板、30 根圆柱、3 道拱门和楼体摆放，封装为 `BuildingFull/model.sdf` |
| [models/Building/model.config](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building/model.config) 和 [model.sdf](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building/model.sdf) | 定义楼体模型、外观和碰撞，调整网格引用路径 |
| [models/Building.dae](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building.dae) | 多层楼体和楼梯的三维网格，原样使用 |

上游 [legbot_bringup 包清单](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/package.xml) 标注 Apache-2.0，[第三方声明](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/THIRD_PARTY_NOTICES.md) 将该许可用于原创集成代码。该版本未单列 `Building.dae` 网格的许可证。引用或再分发场景资源时请查阅[上游许可](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/LICENSE)及第三方声明。

## 1. 在宿主机准备模型

在 NavLab 仓库根目录运行。需要 Python 3 和网络，已有模型时只校验，不覆盖。

```bash
./navlab.sh prepare-scene --download
./navlab.sh prepare-scene --check
```

[准备脚本](../src/navlab_simulation/scripts/prepare_scene.py)读取上表四个文件，补齐 `legbot/` 引用路径，并生成 `BuildingFull/model.config`。NavLab 的世界文件负责加载物理系统、光照和传感器。脚本会校验上游原文件及生成结果的 SHA-256。

**已有本地源码或无法访问 raw.githubusercontent.com** 时，可改用下面的方式。传入的是包含 `src/legbot_bringup/` 的仓库根目录。已有对应版本时只运行最后一行。

```bash
git clone --filter=blob:none --no-checkout https://github.com/Robot-Nav/Legbot_3D_Nav.git ~/Datasets/Gazebo/repos/legbot
git -C ~/Datasets/Gazebo/repos/legbot checkout 44eddc6646213f04181811cee406d270eb66e92f -- src/legbot_bringup/models/Building.dae src/legbot_bringup/models/Building src/legbot_bringup/worlds/Building.sdf
./navlab.sh prepare-scene --source ~/Datasets/Gazebo/repos/legbot
```

### 文件放在哪里，Gazebo 怎么找到它们

```text
~/Datasets/Gazebo/models/legbot/          宿主机
├── Building.dae                          楼体网格
├── Building/
│   ├── model.config
│   └── model.sdf                         楼体外观与碰撞
└── BuildingFull/
    ├── model.config
    └── model.sdf                         完整场地，含东侧楼体
```

[开发容器](../.devcontainer/devcontainer.json)把宿主机 `~/Datasets` 只读挂载到 `/datasets`。在容器内执行 `./navlab.sh prepare-scene --check`，应看到 `/datasets/Gazebo/models/legbot` 校验通过。若自定义 `--dest`，目标应是最终的 `legbot` 目录，需自行同步挂载和搜索路径。默认配置下无需复制到工作区或修改 SDF。

| 引用位置 | Gazebo 查找的资源 |
| --- | --- |
| [building_full.sdf](../src/navlab_simulation/worlds/building_full.sdf) | `model://legbot/BuildingFull` 和仓库内的 [`model://lidar_platform`](../src/navlab_simulation/models/lidar_platform/model.sdf) |
| `BuildingFull/model.sdf` | `model://legbot/Building`，楼体世界位置为 (13, 0, 0) m |
| `Building/model.sdf` | 外观和碰撞都使用 `model://legbot/Building.dae` |

容器的 `GZ_SIM_RESOURCE_PATH` 和 `SDF_PATH` 都含 `/workspace/src/navlab_simulation/models:/datasets/Gazebo/models`。如果只看到楼体，检查是否误用了 `building.sdf`。若文件校验失败，先在空目录用 `--dest` 生成一套对照，保留原模型。

## 2. 选预设并录制

按[快速开始](../README.zh-CN.md#1-准备开发容器和源码)启动开发容器。录包用 Gazebo GPU 雷达，仍需可用的 GPU 渲染环境。只录包时根脚本按需构建仿真包，建图前按快速开始恢复第三方源码。以下命令在仓库根目录运行，宿主机通过运行中的 `lidar-simulation` 容器执行。菜单入口为 **1 仿真与数据采集 → 5 按预设自动录包**。同域不要另开仿真、回放、录包或巡航。

```bash
./navlab.sh record-preset --list
./navlab.sh record-preset south_short --dry-run
./navlab.sh record-preset south_short
```

前两条可在没有 ROS 或容器的宿主机运行。预览只显示计划，不检查 GPU 或场景。实际运行时会启动无界面 Gazebo、等待传感器、录制六个话题、跑完航点、停车、关闭仿真并检查 MCAP。全部使用 **带噪声 IMU**。按历史包大小，短包约 1–2 GiB，完整包约 6–8 GiB，建图输出另计。剩余空间低于短包 3 GiB 或完整包 9 GiB 时会提醒。

| [预设名](../experiments/forward_lidar/presets.py) | 路线和方向 | 安装角 / 离地高度 | 对应实验 |
| --- | --- | --- | --- |
| `south_short` | 南线前七个航点 | 水平 0° / 0.70 m | 旧 04 短包路线，无楼梯 |
| `north_inverted_50` | 北线上楼 | 倒装 180° / 0.50 m | [楼梯排错与多帧融合](reports/forward_lidar/fusion.md) |
| `south_upright_70` | 南线上楼 | 水平 0° / 0.70 m | [旧 04 建图基准](mapping_experiments.md) |
| `north_survey_50` | [北线二、三楼补扫](../experiments/forward_lidar/north_survey.yaml) | 倒装 180° / 0.50 m | 保留一楼、楼梯和四楼航点，二楼进入西侧隔间，三楼绕行西侧 |
| `north_loops_50` | [北线逐层绕行](../experiments/forward_lidar/north_loops.yaml) | 倒装 180° / 0.50 m | 一楼直入，二楼绕行隔间，三楼从另一侧出厅上楼，四楼绕行后停在中央 |
| `north_inverted_70` | 北线上楼 | 倒装 180° / 0.70 m | [高度对照](reports/forward_lidar/height.md) |
| `north_forward_up` | 北线上楼 | 竖装向前 90° / 0.70 m | [单图机身检查](reports/forward_lidar/body.md) |
| `north_forward_down` | 北线下楼 | 竖装向前 90° / 0.70 m | [反向采集对照](reports/forward_lidar/README.md) |
| `north_tilt30`、`north_tilt45` | 北线上楼 | 前倾 30°、45° / 0.70 m | [斜装对照](reports/forward_lidar/tilt.md) |
| `south_inverted_50` | 南线上楼 | 倒装 180° / 0.50 m | 对应当前手动仿真和默认巡航 |

[逐层绕行航点预览](reports/auto_floors/loops_route.png) · `./navlab.sh record-preset north_loops_50 --dry-run` 可检查输出名称。去掉 `--dry-run` 启动采集。共 59 个航点，三维折线 215.13 m，长于原北线，录包需预留更多空间。二楼南廊只走一遍，东侧门内外共用一小段通道。三楼由东北入口进厅，沿北、西、南三侧到东南出口，直接上楼。四楼沿用[旧 04 水平安装路线](../src/navlab_simulation/config/waypoints.yaml)的平面航点，从东侧中段转向大厅中央，终点为世界坐标 (14.5, 0, 4.94) m。雷达仍倒装，离地 0.50 m。全程 `loop: false`，只执行一次。图中红点取自上次补扫的四楼主厅，本次实测见[四楼主厅与跨层路径对照](reports/auto_floors/loops.md)。

要复测[北线补扫实验](reports/auto_floors/survey.md)，运行 `./navlab.sh record-preset north_survey_50`。核验通过后，使用终端打印的实际包名运行 `./navlab.sh mapping --bag "<实际包名>" --frontend pointlio --fusion near20`，再按 [PCT 自动分层](workflows.md#pct-自动分层)读取这次的 `fusion/map.pcd`。预设只改变采集路线，融合方式由建图命令指定。

[北线](../experiments/forward_lidar/north.yaml)绕过第一座拱门北侧，再穿第二、三座拱门。[南线](../src/navlab_simulation/config/waypoints.yaml)穿第一座拱门后绕南侧圆柱区。上楼从室外到四楼，下楼反向。角度绕机体 +Y 轴，高度为平地扫描中心离地距离。录包中的点已转到 `lidar_link`，回放无需再转轴。旧 03 用理想 IMU 且有缺样，只保留历史对照。

需要多组时，在同一条命令中按顺序列出预设。例如下面两条分别录制融合对照和竖装方向对照，按需选一条。

```bash
./navlab.sh record-preset north_inverted_50 south_upright_70
./navlab.sh record-preset north_forward_up north_forward_down
```

## 3. 检查结果

- 录包在 `bags/<实际包名>/`，含 `metadata.yaml` 和 MCAP。首次使用[历史规范名](reports/forward_lidar/README.md#录包命名)，若包或工作目录已存在则追加 `_repeat_<时间戳>`。以运行时打印的名称为准。
- 在 `data/recordings/<实际包名>/` 查看 `scene.sdf`、`route.yaml`、`bridge.yaml` 和进程日志。通过话题、时间戳、航点、视场和 IMU 核验后才写入 `result.json`。失败会停止后续预设，可能留下未完成的包。先查同目录日志，再用 `./navlab.sh check-bag bags/<实际包名>` 排查。
- 预设复现采集条件。起停等待、传感器噪声和调度会改变样本与帧数。要逐帧对比融合策略，各组必须复用同一次录包或同一份前端归档。历史报告中绑定地图摘要、原始时间戳或旧归档路径的检查仍需原始数据。

## 用录包建图

运行 `./navlab.sh`，选 **2 建图 → 1 离线建图 → 数据包**，按实际包名选择。也可复制录制完成时打印的命令。菜单里要复用归档做多帧融合时，在高级参数把归档间隔改为 1。下面按首次录制北线倒装 0.50 m 举例，全帧归档供后续融合复查。

```bash
bag=building_full_north_inverted_h50cm_ascent_noisy
./navlab.sh mapping --bag "$bag" --frontend pointlio --stride 1
```

成功后查看终端输出的 `frontend/map.pcd`。对照多帧和近距过滤时，按[融合操作](workflows.md#点云融合)复用这份归档，不需要重新录包。

## 实测记录

2026-12-30，预设采集 v1，NavLab 基线 `ee3ba57` 加本次脚本。在线下载和本地源码两种准备方式在空目录中生成的五个文件，均与实验机原模型逐字节相同。九个预设逐一检查生成的航点和安装角。以下为本轮实际录制并建图的一组。

| 输入或测量 | 南线短包实测 |
| --- | --- |
| 配置 | `south_short`，0°，0.70 m，带噪声 IMU，独立 ROS 域 181 |
| 本地包名 | `building_full_south_upright_short_noisy_repeat_20261230_152959_691566` |
| 采集 | 7 个航点，25.72 m，408 帧点云，8,160 条 IMU，408 帧均有同戳 IMU、真值与时钟 |
| 建图 | `pointlio --stride 1`，首点保留，5 cm 地图体素，无后端。批次 `20261230_153214_899792`，407 对位姿与扫描，720,949 个地图点 |
| 独立评分 | 首个共同位姿对齐，407 个同戳位姿的位置 RMSE 为 1.08 cm。只覆盖室外短路线 |

历史 04 短包有 679 帧，起停时长不同。上表仅用于检查从采集到建图的流程，不作为楼梯覆盖率或跨层导航的依据。
