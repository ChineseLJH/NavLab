# 离线建图后端设计

[文档首页](README.md) · [后端准备](workflows.md#后端准备) · [重新优化](workflows.md#重新优化) · [批量评估](workflows.md#批量评估)

[命令行入口](../navlab.sh)面向 Jazzy 开发容器和当前 Gazebo 快照数据。前端菜单仍可独立使用。下表区分原生 SLAM 和外部里程计。所有路线都可选 HBA，输入为逐帧或按固定步长选取的点云与同一时刻的位姿。

[五条路线测试报告](reports/backend_04/README.md)记录本次实际运行入口、评估口径、轨迹误差和地图切片。

## 三条路线，五组实验

| 路线 | 全局建图 | HBA 的初始位姿 |
| --- | --- | --- |
| FAST-LIO2、Point-LIO、DLIO | B3 RTAB-Map 核心库处理外部位姿和三维点云，保留数据库 | 前端原始位姿或 RTAB-Map 优化位姿 |
| GLIM | B2 原生 GPU 里程计、子地图、全局几何优化。B1 原生 Pose Graph 暂留作扩展 | GLIM 的 `traj_lidar.txt` |
| KISS | B5 从本地源码构建 KISS-ICP 与 KISS-SLAM，执行原生图优化或导入已有轨迹 | KISS-SLAM 最终 TUM 轨迹 |

B4 HBA 是独立精化阶段。先固定 Point-LIO 归档，对比基础拼图、仅 RTAB-Map、仅 HBA、RTAB-Map 后接 HBA。随后在 GLIM 和 KISS 各自的原生轨迹上比较精化前后。FAST-LIO2、DLIO 用于复核。KISS 切图会重置局部里程计，独立 E4 只能作系统参考。相同输入和相同时间戳上的前后差才用于判断精化收益。

## 一次运行五条路线

首次在 Jazzy 开发容器准备依赖。宿主机从仓库根目录调用相同的脚本，使用运行中的 `lidar-simulation`。需要 GPU、GLIM 镜像和已按清单检出的上游源码。首次编译 KISS 需要联网。

```bash
./navlab.sh prepare-backend all
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark bags/building_full_south_upright_ascent_noisy
```

`all` 保留原来的公共后端构建范围，包含 RTAB-Map 和 HBA。两种原生系统分别准备。后续运行只需最后一条命令。若更新了前端的 ROS 节点，首次执行可设置 `NAVLAB_REBUILD=1`。

[批量入口](../src/navlab_bringup/scripts/benchmark.py)串行处理三种 LIO、GLIM、KISS-SLAM。三种 LIO 保留所有配对点云，原生系统保留各自的优化前后轨迹。取五条路线的精确纳秒时间戳交集，从第一个共同位姿起每 `--stride` 帧选一帧，默认值为 10。真值仅在选帧后独立核验和评估。每组后端都使用这份选帧清单。三种 LIO 各有四个结果，两种原生系统各有三个，共 18 组。HBA 至少需要 55 个共同采样点。

```bash
# 较短的全流程检查
./navlab.sh benchmark bags/building_full_south_upright_ascent_noisy --frames 321 --stride 5
# 只重建评估与报告，指定实际批次目录
batch=$(ls -dt data/benchmarks/*/ | head -1)
./navlab.sh report "$batch"
```

默认每轮写入 `data/benchmarks/<批次目录名>/`，可通过 `--output` 改变父目录。容器内打印的 `/workspace/` 对应宿主机项目根目录。整包会保存多份逐帧点云，需预留数 GB 空间。移动结果时应保留完整批次和相对软链接。

| 路径 | 内容 |
| --- | --- |
| `benchmark.json` | 批量算法状态、输入轨迹、公共时间戳数量、步长和真值路径 |
| `raw/` | 三种前端归档及 GLIM、KISS-SLAM 的原生输出和来源记录 |
| `results/` | 各阶段位姿、地图、数据库与 HBA 工作文件，`_direct` 表示跳过 RTAB-Map |
| `reports/<时间>/` | 每次评估独立生成 Markdown、离线 HTML、轨迹曲线、三组切片、CSV 与详细 JSON |

算法阶段完成后调用[报告入口](../src/navlab_bringup/scripts/benchmark_report.py)。若评估中断且 `benchmark.json` 状态为 `complete`，可单独执行 `report`，无需重跑算法。该命令接受新批次目录。旧版实验记录沿用[原报告](reports/backend_04/README.md)。交互 HTML 可单独复制，所有切片和指标均已内嵌。

## 运行

在仓库根目录执行。首次更新前端后重建一次。构建只写工作区，RTAB-Map 使用本地核心库及内置 TORO 求解器，未启动第二套里程计。上游构建摘要标注 TORO 含非商业许可限制。HBA 复用开发镜像隔离目录的 GTSAM，在构建目录生成去除 ROS 1 入口的离线版本。没有该依赖时可单独准备 `rtab`。原生 GLIM 需要 GLIM GPU 开发镜像和可用 GPU。

```bash
./navlab.sh prepare-backend all
NAVLAB_REBUILD=1 ./navlab.sh pointlio bag:=bags/building_full_south_upright_ascent_noisy archive_stride:=10 rviz:=false
# 选择刚生成的目录，三次处理复用同一批点云。all 构建 RTAB-Map 与 HBA，GLIM 单独准备
run=$(ls -dt data/pointlio/*/ | head -1)
./navlab.sh backend "$run" --backend rtabmap
./navlab.sh backend "$run" --hba
./navlab.sh backend "$run" --backend rtabmap --hba
```

`archive_stride:=0` 默认不存逐帧点云，1 保留全部，10 从第一个有效配对起每十帧保存一次。可将 pointlio 换为 fastlio2 或 dlio。索引以消息头纳秒时间戳为准。结果目录中的编号 PCD 链接引用原始归档，重跑和搬迁时保留该目录。RTAB-Map 采用[纯点云 ICP 和空间邻近检测配置](../src/navlab_mapping/config/rtab.json)，里程计协方差沿用核心接口默认单位阵。回环数为图中去重后的闭合边数，需独立核验真伪。

```bash
./navlab.sh prepare-backend glim_native
./navlab.sh backend bags/building_full_south_upright_ascent_noisy --native glim --frames 321 --stride 5 --hba
./navlab.sh prepare-backend kiss_slam
./navlab.sh backend bags/building_full_south_upright_ascent_noisy --native kiss_slam --stride 10 --hba
```

两种原生系统省略 `--frames` 时处理整包，指定 `--trajectory 路径` 时直接导入已有 TUM 并跳过原生计算。原生导入按 `--stride` 选取位姿后逐个精确匹配 `/lidar/points`，仅支持雷达、IMU 与机体重合且无逐点时差的仿真输入。用相同包和原始时基，不可用独立录制的轨迹代替。两层 HBA 当前至少取 55 帧，长路线建议先抽帧控制内存。算法工作文件为独立副本，保留初始全局坐标系。

每次运行打印独立目录。查看 `run.json` 的状态、实际配对数与阶段耗时。用 `./navlab.sh view 结果目录` 查看最终地图和轨迹。输入轨迹为 `frontend.tum`（原生路线中为精化前的原生结果），同帧集地图为 `baseline.pcd`。中间结果为 `rtab.tum`、`closures.csv`、`rtabmap.db`，串联时另存 `rtab.pcd`。最终结果为 `optimized.tum`、`map.pcd`。启用精化时另存 `hba.tum`。容器内可运行 `python3 src/navlab_evaluation/scripts/evaluate_trajectory.py 结果目录 --truth 参考轨迹 --stage optimized`，阶段可选 frontend、rtab、hba、optimized。

## 模块与数据流

```text
原始包 ─┬─ navlab_localization → 配对观测归档 ┬─ B3 RTAB-Map 核心库
        │                                     └─ B4 HBA（可跳过 B3）
        ├─ GLIM 原生局部建图 → 子地图 ────────── B1 / B2
        └─ KISS-SLAM 原生流程 ───────────────── B5
                         ↓
           可选 HBA → navlab_mapping 轨迹导出与地图重建
                         ↓
           navlab_evaluation ← 独立参考轨迹
```

| 模块 | 责任与边界 |
| --- | --- |
| navlab_bringup | 选择数据包、方案、配置和输出目录，检查依赖与输入，管理进程、退出状态和取消。沿用现有 `mode=offline/realtime` 表示播放节奏。 |
| navlab_localization | 保留现有前端注册和 `/lio/odom`、`/lio/cloud_body` 输出。普通前端运行默认不归档逐帧点云。 |
| navlab_mapping | 维护方案注册表、输入转换、独立进程适配、轨迹和地图导出。算法原生图、子地图与数据库由各适配器保存。 |
| navlab_evaluation | 独立读取结果和真值，核对时间覆盖、误差、地图质量与资源开销。真值不进入算法输入、选帧和回环判定。 |
| third_party | 保留固定版本上游源码，NavLab 的构建、配置和适配代码放在自有包内。 |

### 接口边界

三种 LIO 共用 [ROS 2 记录节点](../src/navlab_mapping/scripts/map_recorder.py)。[离线入口](../src/navlab_mapping/navlab_mapping/offline.py)通过 `archived()` 读取它们的归档，通过 `native()` 配对 GLIM 和 KISS-SLAM 的原生轨迹与包内点云。GLIM 与 KISS-SLAM 共用[仿真消息读取器](../src/navlab_mapping/navlab_mapping/snapshots.py)，均可直接运行或导入已有轨迹。两条输入分支都把时间戳、位姿和编号点云交给同一个 `run()` 执行后续阶段。

读取结果时需区分 `frontend.tum` 的含义。对三种 LIO，它是外部前端轨迹。对原生路线，它是导入的原生结果，可能已经完成全局优化。比较原生优化前后时，GLIM 取同次运行的 `odom_lidar.txt` 和 `traj_lidar.txt`，KISS-SLAM 取原生运行脚本另存的优化前后轨迹。

现有 `mode=offline/realtime` 管理播放节奏。后端由 `backend` 子命令执行离线作业。当前文件归档是 `frontend.tum` 与 `clouds/<时间戳纳秒>.pcd`，不要求另录前端包。每条链路有独立输入检查，缺帧、非有限值或非法四元数导致失败。HBA 的 `pose.json` 实为按空格分隔的 `tx ty tz qw qx qy qz`，转换时同步保留纳秒索引。不得将累计 PCD 作为逐帧输入。

## B5 源码与依赖

[准备脚本](../src/navlab_mapping/scripts/prepare_kiss.sh)先检查 `kiss-icp` 和 `kiss-slam` 工作树干净，提交与 [third_party.repos](../src/third_party/third_party.repos) 一致。通过 `git archive` 在 `build/navlab_kiss/` 下展开源码，从本地 `kiss-icp/python` 与 `kiss-slam` 构建两个 wheel。保留相邻的 `cpp/kiss_icp`，确保绑定使用同一份 C++ 核心。上游 CMake 按需拉取 Sophus、robin-map、Bonxai、SuiteSparse、g2o 等依赖。无需全局安装 KISS。

独立虚拟环境复用镜像中的 NumPy 和 SciPy，附加包版本见[运行依赖](../src/navlab_mapping/config/kiss_runtime.txt)。使用 MapClosures 2.0.2、Open3D 0.20.0。构建失败会报错，不自动切回发布包。更换提交或依赖后重新执行准备命令。

[适配器](../src/navlab_mapping/navlab_mapping/kiss_native.py)按时间顺序把快照点云传给[原生进程](../src/navlab_mapping/navlab_mapping/kiss_worker.py)，无须预生成整包二进制缓存。沿用 100 m 切图距离、1 m 里程计体素、6 个配准线程，关闭快照不需要的逐点去畸变。每次保存 `before.tum`、`coarse.tum`、`after.tum`、两张 g2o 图、配置、统计、依赖清单和源码提交、wheel 摘要、导入路径。历史发布包实验原样保留。单独运行时这些文件位于输出目录的 `kiss_slam/`，批量运行时位于 `raw/kiss_slam/kiss_slam/`。

## 验收与取舍

- 每组报告原始帧数、输出帧数、共同时间戳和覆盖率。组内对比沿用同一首帧参考系，组间按首个共同位姿对齐真值，不做全程拟合。报告位置及姿态 RMSE、最大和终点误差、分段相对误差。关键帧结果与全帧结果分列。
- 同一观测集按 5 cm 体素重新拼图，检查同一墙面、楼板及楼梯的厚度、重影和覆盖。接受的回环单独核验跨层误配。轨迹误差下降但地图变差时保留两项结论。
- 分开记录前端、后端、数据转换和重建耗时，以及完整流程耗时、峰值内存、显存和存储。共享缓存节省的时间单列。性能比较在同一硬件上串行运行并复测。
- 首包用于筛选。入选方案再用独立数据验证地图重定位和楼层连接，避免凭单次 RMSE 选择导航地图。
