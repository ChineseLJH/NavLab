# navlab_bringup

本目录负责组合启动 NavLab 的各个模块，集中管理数据源、参数、话题映射和节点生命周期。当前已接入 KISS-ICP、FAST-LIO2、Point-LIO、DLIO 和[可选的 GLIM GPU 前端](../navlab_localization/README.md#glim-gpu-里程计)，也可独立启动先验地图定位或离线定位复测。

按菜单操作或复制命令时，请看 [navlab.sh 操作手册](../../docs/workflows.md)。手册列出了各步需要的输入、运行顺序、结果目录和常见问题。

[地面分割实验](../../docs/reports/ground_segmentation/README.md)独立运行，不随定位节点启动。

## 命令入口

用户统一运行 [navlab.sh](../../navlab.sh)。根脚本处理本机菜单、参数预览和容器转发。用 `./navlab.sh --lang zh` 或 `./navlab.sh --lang en` 选择语言，子命令和容器沿用相同的 `NAVLAB_LANG`。以下脚本在源码工作区内使用。

| 要修改的功能 | 对应文件 |
| --- | --- |
| 使用说明、交互菜单和地图管理 | [cli_help.py](scripts/cli_help.py) · [mapping_menu.py](scripts/mapping_menu.py) |
| 宿主机 `./navlab.sh floors MAP.pcd OUTPUT` | [PCT 分层与双向查询](../../experiments/traversability/auto_floors.py) · [依赖和看图方法](../../docs/workflows.md#pct-自动分层) |
| ROS 环境、前端启动和地图预览 | [ros_commands.sh](scripts/ros_commands.sh) |
| 仿真、采集与检查 | [run_simulation.sh](scripts/run_simulation.sh) |
| 在线定位与离线复测启动 | [run_localization.sh](scripts/run_localization.sh) |
| 单次建图与批量评估 | [mapping.py](scripts/mapping.py) · [benchmark.py](scripts/benchmark.py) |

[快速开始](../../README.zh-CN.md#2-生成两份录包)用 [synthetic_bags.py](scripts/synthetic_bags.py) 直接写两份 MCAP。该工具无需运行 Gazebo，输出不含控制指令和 TF。

## 组合方式

| 使用场景 | 协调的模块 |
| --- | --- |
| 下位机仿真 | `./navlab.sh simulation control:=platform` 启动[平面控制与反馈](../../docs/platform_interface.md)。与采集巡航互斥 |
| 仿真采集 | 传感器、话题桥接、航点巡航和原始数据录制。局部避障待接入 |
| 离线建图 | 数据回放、里程计、点云拼接、可选的全局优化和地图导出 |
| 已知环境定位 | 地图加载、初值设置、持续定位与离线复测。平地导航控制由[独立实验](../../docs/reports/avoidance/README.md)另行启动，[统一脚本](../../docs/workflows.md#闭环导航实验)默认运行平滑复核和 MPPI。室外用 A* 改道，跨层跟踪已有 PCT 路径，前视对照用 `--controller lookahead` |

## 数据源切换

前端可读取实时传感器或原始数据包。通过 `archive_stride:=10` 可每十个配对保存一帧机体系点云，独立调用前端时默认关闭。也可用[离线后端](../../docs/backend_design.md)命令 `./navlab.sh backend` 单独启动，读取前端归档或原生系统数据。

启动时为每条输入选择一个来源，统一仿真或回放时钟，避免重复发布坐标变换和控制指令。结束回放后，等下游处理完积压数据再保存结果。数据格式转换由对应模块负责。

通过 `./navlab.sh benchmark bags/building_full_south_upright_ascent_noisy` 启动[五路线批量评估](../../docs/backend_design.md#一次运行五条路线)，根据精确共同时间戳选择后端输入，自动生成报告。录制与回放示例见[离线建图实验](../../docs/mapping_experiments.md)。

## 建图入口与模式切换

在工作区根目录执行 [`./navlab.sh`](../../navlab.sh) 打开[菜单](scripts/mapping_menu.py)。`b` 返回主页，`q` 退出。预览读包配置需要 PyYAML，实际运行使用 `lidar-simulation` 容器。新开发容器使用普通用户 `ubuntu`，与根脚本的默认 ROS 域均为 168。运行 `./navlab.sh test` 可增量构建并执行工程与实验单元测试，详见[开发环境与测试](../../docs/workflows.md#开发环境与测试)。

1. **仿真与数据采集**。选 **1 → 5 按预设自动录包** 可在单终端运行[南北线预设（含二、三楼补扫和逐层绕行）](../../docs/recording.md)。手动三终端默认走南线上楼，倒装 180°、起点离地 0.50 m，启动时可选 IMU。包名只决定保存目录。北线参数见[预设和独立脚本对照](../../docs/reports/forward_lidar/README.md#北线录包与参数)，旧录包沿用原坐标。用三个终端先后启动静止仿真、录包和巡航。等传感器稳定、录包端已订阅后再启动巡航。停车后先停止录包，再关闭仿真。可选「检查录包时间戳」。对应命令为 `simulation imu_profile:=noisy`、`record NAME`、`follow`、`check-bag bags/NAME`，均以 `./navlab.sh` 开头，三个终端使用相同的 `NAVLAB_DOMAIN_ID`。
2. **建图**。选择离线建图、实时建图或复用前端归档。选定路线后可修改高级参数。开始运行时会打印等价命令。
3. **批量实验与评估**。选择数据包跑五条路线，或从已有完整批次重新生成报告。
4. **地图管理**。在建图结果或地图库输入 `/关键词` 筛选路径、数据包和算法。空格组合多个条件，`/` 清空，`n` 和 `p` 翻页。选择编号后可查看、导出或校验[正式地图](../navlab_mapping/README.md#三维定位地图库)。
5. **先验地图定位**。选择地图版本后，在线模式订阅已有前端，选择 GICP、VGICP 或 NDT-OMP，默认由 3D-BBS 全图搜索初值，也可选择单位变换或输入初始修正量。离线模式筛选带真值和逐帧扫描的独立归档，可比较全部三种方法。菜单会排除建图所用的同路径录包，仅在选择单位变换时要求原点和朝向一致。

在线模式不会启动传感器、前端或建图记录器。两端用相同的 `NAVLAB_DOMAIN_ID`（根脚本默认 168）。如果前端直接通过 ROS 2 启动，将根脚本的 `NAVLAB_DOMAIN_ID` 设为该前端实际的 `ROS_DOMAIN_ID`。详见 `./navlab.sh localize --help` 和[定位接口表](../../docs/localization_interfaces.md#6-构建与运行)。第 6 项导航仍为预留入口。

采集完成后用 `./navlab.sh check-bag bags/NAME` 检查。仿真各话题的订阅建立时刻可能不同，即使中间没有丢帧，第一帧点云仍可能缺少对应的 IMU 或真值。用于同步建图评估的包应通过全段时间间隔和首尾覆盖检查，时钟、IMU 和真值的 `exact scan stamps` 均应覆盖全部点云。若起止边界不完整，请保留原包并换名复录。配置预览只读取元数据，不能代替逐帧检查。

### 单路线建图

[流程管理脚本](scripts/mapping.py)使用同一套规则检查菜单选项和命令行。追加 `--dry-run` 可检查输入与兼容性，不启动 ROS，也不创建结果目录。实际运行前另检查后端依赖。首次准备见[后端说明](../../docs/backend_design.md)。

| 前端 | 离线后端 | HBA 精化 |
| --- | --- | --- |
| `fastlio2`、`pointlio`、`dlio` | `none` 或 `rtabmap` | 可直接精化前端，或精化 RTAB-Map 的结果 |
| `glim` | `none` 或 `glim` | 仅原生全局建图后 |
| `kiss_icp` | `none` 或 `kiss_slam` | 仅 KISS-SLAM 后 |

```bash
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio --backend rtabmap --refine hba
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend dlio --refine hba --stride 5
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend glim --backend glim
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend kiss_icp --backend kiss_slam
./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --mode realtime --frontend fastlio2 --rviz
./navlab.sh mapping --archive "data/mapping/building_full_south_upright_ascent_noisy/<时间戳>/frontend" --backend rtabmap
```

- **[点云融合](../../docs/workflows.md#点云融合)**。离线 LIO 选无后端、不精化后，可选 `--fusion first`（默认）、`multiframe` 或 `near20`。后两项固定间隔 1，支持 `--archive` 复用逐帧前端。近距过滤依赖 SciPy，可能误删踏面和障碍。融合阶段沿用原轨迹，仅做前端轨迹评分。
- **参数**。`--voxel` 默认 0.05 m。`--frames` 默认 0，读取全部输入。三种 LIO 使用首点保留时默认每 10 帧归档一次，纯前端可用 `--stride 0` 关闭。原生全局建图默认每 10 帧采样一次。HBA 最少需要 55 个有效关键帧，IMU 初始化会消耗部分输入。可减小 `--stride` 或增加帧数。
- **实时**。只运行前端。`--rviz` 在实时模式显示正在生成的地图，回放完成后关闭 RViz 才会结束进程。离线模式在评估结束后显示最后阶段。Gazebo 使用 `--sim`，不加 `--rviz` 时无界面巡航。
- **重新优化**。`--archive` 指向含 `frontend.tum`、`clouds/` 和 `run.json` 的 LIO 前端目录，自动沿用前端、体素和归档间隔。可增加采样间隔到原值的整数倍。新实验引用原始归档，不复制整套扫描，不改动原实验。GLIM 和 KISS-SLAM 原生流程需要从 MCAP 运行，使用原生系统自身优化前后的轨迹。
- **结果**。`data/mapping/<数据集>/<时间戳>/` 下的 `config.yaml` 记录参数，`run.json` 记录状态和各阶段路径。运行过的阶段分别保存到 `frontend/`、`fusion/`、`backend/`、`hba/`，前端日志在 `logs/`，后端日志随各阶段保存。前端归档、后端和 HBA 之间有相对链接，清理实验时需保留被引用的数据。导出到地图库的版本可独立使用。
- **评估**。真值只供独立评分。后端与 HBA 路线按最后阶段的共同时间戳取相同点云，必要时重新拼接前端采样地图，计算首姿对齐的轨迹误差和 10 cm 阈值的地图 F1，写入 `evaluation/metrics.csv` 和 `errors.csv`。这里的采样起点可能与五路线批量评估不同。只有前端或真值时刻不全时，使用单阶段轨迹评估。缺少真值时自动跳过，也可用 `--no-eval` 关闭。

### 独立前端入口

独立入口沿用 ROS launch 的参数写法。回放时显式指定本机已有的包，省略 `bag` 会使用早期默认值 `bags/building_full_01`。以下命令任选一条。

```bash
./navlab.sh fastlio2 source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=true
./navlab.sh pointlio source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=true
./navlab.sh dlio source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=true
./navlab.sh kiss_icp source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=true
./navlab.sh kiss_icp source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=realtime rviz:=true
./navlab.sh kiss_icp source:=sim follow:=true rviz:=true
```

[公共启动文件](launch/mapping.launch.py)按顺序启动可选的 RViz 与轨迹显示、地图记录器、里程计和输入源。默认每步间隔 2 秒，`startup_delay:=0` 可关闭。使用 `./navlab.sh kiss_icp --show-args` 查看全部参数。默认 ROS 域为 168，可设置 `NAVLAB_DOMAIN_ID` 隔离不同任务。源码变更后可设置 `NAVLAB_REBUILD=1` 重新构建。

| 输入 | 运行方式 |
| --- | --- |
| `bag` + `offline` | [读包节点](scripts/bag_source.py)直接读取仿真 MCAP，最多允许 4 帧等待处理确认。按帧时间戳核对记录器的确认，全部完成后请求保存。 |
| `bag` + `realtime` | 同一节点按雷达时间戳差调度扫描，目标为原速。发帧时不等拼图确认，结束时核对实际配对数。过载可能造成延迟或缺帧。 |
| `sim` | 启动 [Gazebo](../navlab_simulation/README.md) 与桥接。默认静止，`follow:=true` 自动巡航，真值 TF 隔离到 `/ground_truth/tf`。 |

KISS-ICP 只需雷达数据，FAST-LIO2、Point-LIO、DLIO 和 GLIM 还要求同一时钟的 `/lidar/imu`。读包时按前端需求转发传感器消息，真值里程计仅供可视化与评估。按扫描时间发布 `/clock`，不回放控制指令或真值 TF。未指定 Fast DDS 配置时使用[建图进程专用配置](config/fastdds.xml)，每个参与者使用 32 MiB 共享内存段。

## 显示与保存

建图视图从仿真的 `lidar.rviz` 生成，视角固定在 `odom`。默认累积最近 5 秒的 `/lio/cloud_body`，红色为当前扫描，RGB 三轴标出估计位姿，绿色线为轨迹。默认启用 **Accumulated map**，运行中稀疏预览全程，读包正常结束后一次性显示完整降采样地图。勾选 **Ground Truth** 查看仿真轨迹。预览不参与拼图。

独立调用前端时，结果写入 `data/<前端>/<时间戳>/`。查看 `timing.csv` 的逐帧明细和 `performance.json` 的耗时分布。等待保存提示后可关闭 RViz。提前 Ctrl+C 会尽量保存已处理的部分，核对 `run.json` 中的状态和帧数。详情见[地图记录](../navlab_mapping/README.md)与[评估说明](../navlab_evaluation/README.md)。

## 重新查看结果

在工作区根目录运行 `./navlab.sh view`，RViz 会显示最近保存的 `map.pcd` 和同目录的 `optimized.tum` 或 `frontend.tum` 轨迹。用 `./navlab.sh view data/fastlio2/<时间戳>` 指定某次运行。查看时只加载已有结果，使用独立话题，不启动里程计或回放数据。
