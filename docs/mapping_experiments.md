# 离线建图实验与前端回放

[文档首页](README.md) · [离线建图操作](workflows.md#离线建图) · [五个前端的整包测试](#五个前端的整包测试) · [前端调参](#前端调参指南) · [后端复测](reports/backend_04/README.md#统一批量入口复测)

本页记录 BuildingFull 场景的前端对比、参数试验和后端对照。整包基准使用 `bags/building_full_south_upright_ascent_noisy`（旧名 `building_full_04`），南线水平正装 0.70 m，带噪声 IMU。01、02 只用于[历史数据对比](#历史数据与短测)。录包不随仓库分发，复录时请使用[新的包名](#测试包如何采集)。

现有录包的[名称对照、IMU 核查与北线实验](reports/forward_lidar/README.md)单独维护。下文沿用历史包名和当时生成的归档路径。

在仓库根目录运行 `./navlab.sh mapping --bag building_full_south_upright_ascent_noisy --frontend pointlio --dry-run` 预览一条路线。去掉 `--dry-run` 后运行，结果保存在 `data/mapping/`。下表列出可选的组合，完整批量评估见[五条路线运行说明](backend_design.md#一次运行五条路线)。

| 实验 | 方案标识 | 前端 | 后端 | 运行方式 |
| --- | --- | --- | --- | --- |
| E1 | fastlio2 | [FAST-LIO2（Ericsii）](https://github.com/Ericsii/FAST_LIO_ROS2/tree/ros2) | B3 · RTAB-Map，可选 B4 | 可选归档后离线处理 |
| E2 | pointlio | Point-LIO | B3 · RTAB-Map、B4 · HBA | 可选归档后离线处理 |
| E3 | dlio | DLIO | B3 · RTAB-Map，可选 B4 | 可选归档后离线处理 |
| E4 | kiss_icp | KISS-ICP | B5 · KISS-SLAM，可选 B4 | 原生运行或导入轨迹，仅用激光 |
| E5 | glim | GLIM | B2 · GLIM 原生后端，可选 B4 | 原生离线运行，激光与 IMU |

## 点云融合对照

比较融合方式时，固定前端轨迹和体素大小。优先从同一份逐帧归档分别生成 `multiframe` 和 `near20`，以归档里的首点图为基线。多帧融合只改变体素代表点，近距过滤还会删除支持帧数较少的体素。两者都保留原轨迹，无法修复累计漂移或补出未采集的踏面。

[菜单和命令](workflows.md#点云融合) · [算法与地图格式](../src/navlab_mapping/README.md#点云融合) · [楼梯踏面与板底复核手册](reports/forward_lidar/fusion.md)

## 第一轮：前端里程计与基础建图

用同一份原始包依次运行 FAST-LIO2、Point-LIO、DLIO、KISS-ICP 和 GLIM GPU。每个前端都要生成地图。按[基础拼图约定](../src/navlab_mapping/README.md)统一体素边长，建议从 5 cm 开始，记录实际参数。下方[独立前端命令](#回放与统计口径)将结果写入 `data/<前端>/<时间戳>/`，默认关闭逐帧点云归档。使用 `mapping` 入口时，三种 LIO 使用首点保留时默认每 10 帧归档一次，可用 `--stride 0` 关闭纯前端归档。

重新加载各组 PCD，在相同区域和视角检查墙壁重影、地面平整度及覆盖情况。结合[轨迹误差与资源开销](../src/navlab_evaluation/README.md)选出 1～2 个前端。若基础地图已满足使用要求，可直接开展定位与导航验证。

### 五个前端的整包测试

`building_full_04` 是这轮五个前端共用的基准包。按默认配置，GLIM 的位置 RMSE 最小，Point-LIO 与它相差约 2 mm，单帧 P95 耗时约为它的五分之一。DLIO 计算最快，但最大位置误差达到 50.70 cm。每组仅运行一次，不能据此给出跨场景排名。

图中 GLIM 为默认配置，GLIM · K5 为关键帧上限从 15 降至 5 的对照组。可直接查看[分段精度](#分段精度与局部放大)、[地图切片](#累计地图切片)和[逐帧耗时](#逐帧耗时与资源开销)。

![默认前端和 GLIM 调参组的精度与 P95 耗时](images/frontend_metrics_04.png)

#### 测试包如何采集

在 ROS 2 Jazzy 容器内使用 Gazebo BuildingFull 场景。旧 04 录制时使用水平正装雷达，扫描中心离地 0.70 m。平台由真值反馈控制，沿南线从室外穿过第一座拱门，进入建筑后沿楼梯上至四层。全程经过 49 个航点，真值轨迹长 226.12 m，最高速度 1.20 m/s，最后两秒静止。这是六自由度载体巡航，不包含四足步态、落足冲击和自主避障。

![04 包真值路线及三段上楼过程](images/route_04.png)

雷达和 IMU 共址、同向，同一扫描内的点使用同一时间戳。运动插件按物理步平滑速度，IMU 保留运动加速度和重力投影。`noisy` 在六轴分别加入高斯白噪声，加速度计和陀螺仪每轴标准差分别为 0.00980665 m/s² 和 0.0007854 rad/s，未额外注入零偏或随机游走。

**回放旧 04**　比较下文指标时，选择 `building_full_south_upright_ascent_noisy`。当前默认模型已改为倒装 180°、离地 0.50 m，无法通过修改包名或 IMU 选项复现旧安装。

**重录旧 04 配置**　按[复现指南](recording.md)准备场景后执行 `./navlab.sh record-preset south_upright_70`。沿用相同航点、0° 水平安装、0.70 m 高度和带噪声 IMU。新包的采样时间和噪声可能不同。

**按现配置另录南线**　按[仿真包说明](../src/navlab_simulation/README.md#启动)准备模型和构建工作区。下面的命令录制当前[南线航点](../src/navlab_simulation/config/waypoints.yaml)，生成一份新的倒装数据。三个终端都在同一容器、同一空闲 ROS 域中执行以下准备命令。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/src/navlab_bringup/config/fastdds.xml
```

```bash
# 终端 1，静止启动，等待点云、IMU 和时钟就绪
ros2 launch navlab_simulation simulation.launch.py follow:=false rviz:=false imu_profile:=noisy

# 终端 2，使用仿真时钟和录制 QoS
ros2 bag record --use-sim-time -s mcap -o bags/building_full_south_inverted_h50cm_ascent_noisy_repeat \
  --qos-profile-overrides-path src/navlab_simulation/config/record_qos.yaml --topics \
  /clock /tf /ground_truth/odom /lidar/points /lidar/imu /cmd_vel

# 终端 3，确认录制端已订阅各话题，保留几秒静止数据后再巡航
ros2 run navlab_simulation follow_waypoints --ros-args -p use_sim_time:=true
```

停车后继续录几秒，在终端 2 按 Ctrl+C，等 MCAP 写盘完成后再关仿真。用 `python3 src/navlab_simulation/test/check_bag.py bags/building_full_south_inverted_h50cm_ascent_noisy_repeat` 核对消息头时间。复录时起止时间和帧数可能变化，比较前端时应始终复用同一个包。

历史 04 原包时长 275.341 s。点云 2753 帧（10 Hz）、IMU 55066 条（200 Hz）、真值 13766 条（50 Hz），三者均无间隔异常。每帧点云都能找到同时间戳的 IMU 和真值。KISS-ICP 仅接收点云，其余四组接收点云和 IMU。真值用于巡航和评分，录下的 `/tf`、`/cmd_vel` 和真值位姿均不作为里程计输入。

#### 回放与统计口径

在 Intel Core Ultra 9 185H 主机上依次离线运行，GLIM 使用可选 GPU 模块。先完成 [GLIM 依赖准备](../src/navlab_localization/README.md#glim-gpu-里程计)。复录后将下方路径替换为新包目录。

```bash
for frontend in fastlio2 pointlio dlio kiss_icp glim; do
    ./navlab.sh "$frontend" source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline \
        startup_delay:=0 rviz:=false map_voxel:=0.05 || break
done
```

全部五组都确认了 2753 帧并保存累计地图，无缺失记录。初始化帧数不同。精度取五组共有的 2743 个时间戳，各轨迹按第一个共同位姿对齐真值，无全程拟合或回环修正。单独运行评估器时起点可能不同。耗时取各组全部有效配对帧的 `frontend_ms`，包含适配开销，排队和地图拼接另计。

| 前端 | 初始化 / 配对 | 位置 RMSE (cm) | 最大误差 (cm) | 终点误差 (cm) | 上楼 RMSE (cm) | 姿态 RMSE (°) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| GLIM | 10 / 2743 | 6.44 | 13.20 | 6.95 | 7.50 | 0.364 |
| Point-LIO | 1 / 2752 | 6.64 | 12.33 | 7.60 | 7.35 | 0.372 |
| FAST-LIO2 | 3 / 2750 | 13.61 | 23.24 | 16.85 | 12.66 | 0.343 |
| DLIO | 1 / 2752 | 14.32 | 50.70 | 25.72 | 8.12 | 0.459 |
| KISS-ICP | 0 / 2753 | 178.29 | 322.24 | 77.90 | 175.15 | 3.365 |

![各前端相对真值的逐帧位置误差](images/frontend_error_04.png)

#### 分段精度与局部放大

按真值竖直速度大于 0.015 m/s 提取三段上楼过程，以各段起止点把路线分为七段。各段沿用整包的对齐变换，没有在楼层入口重新归零。转弯帧单独统计，包含不同楼层和上楼过程中的转向。

![前端在七段路线和转弯时的三维位置 RMSE](images/frontend_segments_04.png)

DLIO 在第一段上楼时的 RMSE 仅 0.91 cm，到四楼平层达到 27.42 cm。GLIM K5 在转弯帧的 RMSE 从默认组的 6.43 cm 降至 5.12 cm，四楼平层却从 7.97 cm 增至 8.60 cm。这里统计的是各段相对真值的偏差，不能直接当作该段新增的漂移。

![第三段上楼附近的水平误差与带符号高度偏差](images/frontend_stair_error_04.png)

第三段上楼约在 223.2 s 结束。DLIO 在 227.5 s 达到 50.70 cm 的三维误差峰值，其中水平误差约 45.0 cm，高度估计偏低约 23.4 cm。随后水平误差回落，高度偏差仍然存在。单靠轨迹无法确定触发原因。

#### 累计地图切片

从各组 `map.pcd` 读取实际累计点云，应用与轨迹相同的首姿对齐。两层都截取世界坐标 X 为 7–23 m、Y 为 −6–7 m 的区域，保持相同朝向和比例。每个投影点以相同大小绘制，未按墙面做二次配准。

![二楼累计地图同范围切片，比较内墙、转角和楼梯](images/frontend_map_2f_04.png)

二楼可以对照左侧横墙与右侧楼梯边缘。KISS-ICP 左侧出现多条错开的轮廓。四楼可对照上方横墙与右侧直角，KISS-ICP 的重影更明显，DLIO 上方横墙在选定高度内较稀疏。切片缺点可能受估计高度、传感器视野及前端过滤影响，不能直接判作整面墙丢失。

![四楼累计地图同范围切片，比较墙面重影和连续性](images/frontend_map_4f_04.png)

#### 逐帧耗时与资源开销

| 前端 | 平均 (ms) | P95 (ms) | 最大 (ms) | 超过 100 ms 的帧数 | CPU (%) | 峰值 RSS (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| GLIM | 62.08 | 84.79 | 105.23 | 2 | 104.91 | 525 |
| Point-LIO | 11.52 | 16.23 | 45.92 | 0 | 86.91 | 248 |
| FAST-LIO2 | 10.96 | 15.41 | 62.04 | 0 | 128.05 | 270 |
| DLIO | 6.43 | 11.76 | 50.19 | 0 | 119.55 | 213 |
| KISS-ICP | 39.86 | 46.20 | 102.22 | 1 | 153.19 | 154 |

CPU 按一个逻辑核为 100% 统计。RSS 只含前端进程驻留内存，不含显存。离线耗时不能证明完整链路实时。

![六组逐帧耗时、100 ms 超时位置和尾部耗时分位数](images/frontend_latency_04.png)

耗时图保留各组全部配对帧，以首帧点云（包内 3.2 s）为零点。精度图以首个共同位姿（包内 4.2 s）为零点，跨图查同一帧时需将耗时图横坐标减去 1 s。GLIM 默认组的 P99 为 88.72 ms，K5 为 70.67 ms。默认组两帧超过 100 ms，其中一帧仅超出约 0.02 ms。

#### 历史数据与短测

下表汇总四次建筑巡航的整包离线测试，单元格为 **三维位置 RMSE（cm） / 平均前端耗时（ms）**。五个前端使用默认配置，GLIM 的关键帧上限为 15。各包独立取五个前端共有的时间戳，以第一个共同位姿对齐真值。耗时仍取各自全部配对帧。不同录制版本的运动、时序和传感器输入有差异，不宜把跨包差值全部归因于噪声。

| 包 | 采集条件 | 点云帧数 | FAST-LIO2 | Point-LIO | DLIO | KISS-ICP | GLIM |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 01 | 旧运动模型，缺少平动加速度 | 2722 | 6.59 / 11.37 | 6.64 / 11.60 | 15.33 / 7.36 | 198.83 / 40.97 | 10.14 / 65.17 |
| 02 | 加入运动加速度，启停有尖峰 | 2760 | 8.32 / 11.50 | 45.37 / 11.92 | 14.39 / 7.29 | 205.57 / 40.23 | 8.68 / 60.57 |
| 03 | 平滑运动，ideal IMU | 2746 | 6.72 / 11.28 | 6.76 / 11.76 | 20.03 / 6.68 | 197.54 / 44.12 | 5.61 / 63.22 |
| 04 | 平滑运动，noisy IMU | 2753 | 13.61 / 10.96 | 6.64 / 11.52 | 14.32 / 6.43 | 178.29 / 39.86 | 6.44 / 62.08 |

01 至 04 的共同位姿数依次为 2712、2750、2736、2743。补测 DLIO 和 GLIM 后，01 至 03 的共同起点后移了 7 帧，原有前端的精度也按新起点重算。原有耗时沿用对应运行的逐帧记录。

GLIM 在 01 至 04 的日志中分别出现 41、33、1、1 次 `IMU prediction is not good` 告警。同期前端耗时超过 100 ms 的帧数分别为 114、0、0、2。前者反映预测质量，后者衡量计算时间，不能仅凭两项计数确定因果关系。

- 01、02 是早期仿真录包，当前配置不能精确复刻。02 的 Point-LIO 误差在第一次上楼时已经增大，末尾急停无法解释全程误差。03 使用仿真时钟录制，静止段缺 1 条 IMU，另缺 1 条时钟，未补样。
- `building_full_04_short` 使用 noisy IMU 单独录制路线前 7 个航点，约 25.72 m，共 679 帧，包含停车静止期。按三组共同的 676 个时间戳统计，全段位置 RMSE 为 Point-LIO 1.21 cm、FAST-LIO2 4.26 cm、KISS-ICP 177.78 cm。与下文截取完整包前 400 帧的调参测试分开看。
- 提交前短测中，Point-LIO 曾在 10 帧合成包离线回放时等待最后 3 个确认超时，原因未确定。换域和原域各复跑一轮，九项回归均通过。GLIM 另用 04 前 50 帧实时回放，初始化 10 帧、配对 40 帧，无缺失。

本地历史汇总 `data/compare_01_04/comparison.csv` 记录 20 组的运行目录、评估区间、误差、耗时分位数及超时帧数。部分旧录包和可重建的中间文件已清理，表中的目录对应测量当时的工作区。

### 前端调参指南

固定输入包、回放模式和保存地图的体素边长，每次只改一个前端参数。先用同一段数据筛选，再用整包验证。比较轨迹时取共同时间戳，以第一个共同位姿对齐真值。耗时取 `timing.csv` 中已配对帧的 `frontend_ms`，另查丢帧和端到端延迟。10 Hz 下单帧预算为 100 ms，离线前端耗时不能单独证明整条链路实时。

下面两组实验均使用含随机 IMU 噪声的 `building_full_04`，关闭 RViz，累计地图使用 0.05 m 体素。数值来自单次运行，项目默认参数保持不变。

#### GLIM GPU 里程计的关键帧数量

按[上游说明](https://koide3.github.io/glim/parameters.html)，增加关键帧可帮助抑制漂移，也会增加匹配开销。固定前端体素 0.25 m，只改 `max_num_keyframes`。整包 2753 帧，初始化 10 帧，两组均配对 2743 帧。

| 关键帧上限 | 位置 RMSE | 终点误差 | 平均耗时 | P95 | 最大耗时 | 超过 100 ms |
| --- | --- | --- | --- | --- | --- | --- |
| 15（默认） | 6.44 cm | 6.95 cm | 62.08 ms | 84.79 ms | 105.23 ms | 2 |
| 5 | 5.24 cm | 8.36 cm | 57.13 ms | 67.80 ms | 85.23 ms | 0 |

减少关键帧后，整体误差和耗时下降，终点误差却增加了 1.41 cm。关注闭环前的累计漂移时应同时检查终点和沿途误差。可以再试 10 帧，并在另一条路线复测。

复现时先编译并运行默认组。在容器内备份 `install/navlab_localization/share/navlab_localization/config/glim/config_odometry_gpu.json`，临时将其中的 `max_num_keyframes` 改为 5，再运行同一命令。两次运行之间不要重新安装定位包，结束后恢复备份。

```bash
./navlab.sh glim source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=false map_voxel:=0.05
```

#### KISS-ICP 的匹配体素

[上游 Python 配置](https://github.com/PRBonn/kiss-icp/blob/main/python/kiss_icp/config/parser.py)在未指定体素时按最大量程的 1/100 取值。参考仿真雷达 40 m 量程，尝试 0.4 m。这里只改变匹配体素 `icp_voxel`，保持保存地图的 `map_voxel` 不变。

```bash
for voxel in 1.0 0.4; do
    ./navlab.sh kiss_icp source:=bag bag:=bags/building_full_south_upright_ascent_noisy mode:=offline rviz:=false \
        frames:=400 icp_voxel:="$voxel" map_voxel:=0.05
done
```

| 匹配体素 | 位置 RMSE | 最大位置误差 | 平均耗时 | P95 |
| --- | --- | --- | --- | --- |
| 1.0 m（默认） | 1.726 m | 2.051 m | 31.84 ms | 34.63 ms |
| 0.4 m | 1.100 m | 1.281 m | 36.23 ms | 46.26 ms |

默认组取整包前 400 帧，试验组只跑前 400 帧。缩小体素后这段的位置 RMSE 降低约 36%，平均每帧多耗时 4.39 ms。去掉 `frames:=400` 可验证全程。两组均未使用回环，不能据此判断 KISS-SLAM 的最终地图质量。

## 第二轮：按需优化与完整系统对比

**[五条建图路线的后端测试报告](reports/backend_04/README.md)** 汇总了 `building_full_04` 上 275 个共同时间戳的 18 组结果。[离线交互版](reports/backend_04/index.html)可任选两组查看误差曲线和地图切片。

依照[后端设计](backend_design.md)，组内比较优化前后的变化，跨路线比较完整系统。此次覆盖 B2 至 B5，B1 待接入。这份历史报告的 B5 采用独立发布包运行并导入轨迹。现可通过[统一批量入口](backend_design.md#一次运行五条路线)使用固定源码复跑。源码版本与构建条件见[后端依赖表](../src/third_party/README.md#建图后端依赖)。

| 实验 | 输入与路线 | 重点检查 |
| --- | --- | --- |
| B1 · GLIM Pose Graph（待接入） | E5 子地图 → 配准 → 相对位姿约束 | 记录候选、通过验证的回环数和优化前后误差。 |
| B2 · GLIM Global Mapping GPU | E5 子地图 → 重叠区域 VGICP 几何因子 | 与 B1 使用相同里程计和子地图，记录 IMU 因子配置差异，比较少回环路段的墙面重影与轨迹误差。 |
| B3 · RTAB-Map | E1 / E2 / E3 外部里程计和机体系点云 → RTAB-Map 核心库 | 验证外部激光惯性里程计与点云输入、时间同步、邻近匹配与地图数据库保存。 |
| B4 · HBA | E2 逐帧或关键帧点云和对应初始位姿 → 离线分层优化 | 在相同帧集上重建优化前后的地图，比较墙面厚度、楼梯连接与轨迹误差。 |
| B5 · KISS-SLAM | 原始激光包 → 原生完整流程 | 先比较本次原生运行的未修正轨迹和优化轨迹，再与 E4 比较系统表现。 |

B3、B4 可复用三种外部前端的归档，B4 也可接在 B3 或原生系统之后。无归档时需从原始包重跑入选前端，或复用已保存的逐帧点云与位姿。累计 `map.pcd` 无法恢复各帧观测。B4 在独立工作目录准备 `pcd/0.pcd` 等编号文件和 `pose.json`，位姿顺序为 `tx ty tz qw qx qy qz`。上游会改写 `pose.json`，须另存初始位姿及帧号与时间戳的对应关系。

### Point-LIO 整包后端对照（早期单项测试）

在 `building_full_04` 上从首个有效配对（3.3 s）起每十帧选一帧。四组均有 276 个时间戳精确匹配真值，按首个共同位姿对齐。HBA 使用两层、两个线程。五条路线横评从 4.2 s 起选取 275 帧，采样时刻不同，两次精化结果应分开解读。

| 处理方式 | 三维位置 RMSE (cm) | 最大误差 (cm) | 终点误差 (cm) |
| --- | ---: | ---: | ---: |
| Point-LIO | 6.66 | 12.05 | 7.67 |
| + RTAB-Map | 6.66 | 12.05 | 7.67 |
| + HBA | 12.07 | 21.84 | 19.26 |
| + RTAB-Map → HBA | 12.49 | 21.03 | 14.49 |

RTAB-Map 数据库包含 276 个节点和 275 对相邻边，无闭合边。另将前 30 帧按索引 0 到 29 再倒序到 0 重放，赋予递增时间戳，获得 25 条去重后的空间邻近闭合边。该合成测试仅验证接口。当前采样和参数下，HBA 增大了轨迹误差，保留为可选步骤。地图几何质量还需单独评估。

## 启动与回放

当前[启动模块](../src/navlab_bringup/README.md)通过 `./navlab.sh mapping` 组合输入、前端、后端和精化阶段。下表沿用早期实验的路线名称，命令行没有 `pipeline` 参数。读包节奏由 `--mode offline` 或 `--mode realtime` 控制，实时模式仅运行前端。

| 历史分类 | 数据流 | 当前 `mapping` 参数示例 |
| --- | --- | --- |
| `frontend` | 原始包 → 前端 → 估计轨迹与累计 PCD | `--bag building_full_south_upright_ascent_noisy --frontend pointlio` |
| `direct` | 原始包 → 前端归档 → 独立后端 | `--bag building_full_south_upright_ascent_noisy --frontend pointlio --backend rtabmap` |
| `backend` | 已有前端归档 → 独立后端 | [`--archive "$archive" --backend rtabmap`](workflows.md#重新优化) |
| `native` | 原始包 → 完整 SLAM 框架 → 原生结果 | `--bag building_full_south_upright_ascent_noisy --frontend kiss_icp --backend kiss_slam` |

首次使用后端先[准备依赖](workflows.md#后端准备)。只改外部后端参数时可复用带 `frontend.tum`、`clouds/`、`run.json` 的 LIO 归档。更改传感器外参、时间处理、前端参数或代码后应重新生成对应输入。

## 可选：手动录制与回放示例

现行后端按文件交接，重跑请用[归档重新优化](workflows.md#重新优化)。下面保留早期针对话题式后端的接口设想。当前工程未提供该后端订阅节点和保存服务，不能把这里的前端 rosbag 直接传给 `--archive`。

<details>
<summary>历史方案 · 01 包与话题式后端</summary>

各终端加载相同的 Jazzy 工作区、使用同一独立 ROS 域，工作目录为 `/workspace`。停止在线仿真，所有算法节点启用 `use_sim_time`。示例以 E1 为例。

1. 启动[前端适配器](../src/navlab_localization/README.md)及外参。直连时同时启动 [后端](../src/navlab_mapping/README.md)。先启动录制器，确认订阅建立后再播放原始包。

   ```bash
   mkdir -p bags/frontend/building_full_01/fastlio2_v1
   ros2 bag record -o bags/frontend/building_full_01/fastlio2_v1/bag \
     /lio/odom /lio/cloud_body /clock
   ```

2. 另一终端回放原始包。仅播放已有时钟和传感器，隔离真值 TF、真值里程计与控制指令。

   ```bash
   ros2 bag play bags/building_full_01 --topics /clock /lidar/points /lidar/imu
   ```

3. 原始包结束后等前端处理完最后一帧，再用 Ctrl+C 结束录制。用 `ros2 bag info bags/frontend/building_full_01/fastlio2_v1/bag` 核对消息数并保存前端配置与外参。直连时等后端处理完再保存结果。
4. 单独重跑后端时，关闭前端、录制器和旧的后端实例。启动全新后端，确认订阅就绪后执行下列命令。

   ```bash
   ros2 bag play bags/frontend/building_full_01/fastlio2_v1/bag \
     --topics /clock /lio/odom /lio/cloud_body
   ```

5. 等后端排空队列、完成最终优化，调用保存服务。核对接收、配对、处理、丢弃计数后再评估。

两次回放都已有 `/clock`，不要追加 `--clock`。实机原始包若无时钟，首次回放时用 `--clock` 生成并录入前端包。录制时间只决定回放节奏，配对和轨迹导出使用消息头时间。

</details>

## 回放一致性验收

对比首次运行与归档复测时，复用相同的前端扫描、轨迹、采样间隔和后端参数。先核对 `run.json` 的完成状态与实际帧数，再检查配对和关键帧时间戳、回环与最终轨迹。完整输出见[后端运行说明](backend_design.md#运行)。
