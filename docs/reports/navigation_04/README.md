# C4 · 用 Point-LIO 地图按目标规划

[报告索引](../README.md) · [南线水平 0.70 m · 04 录包对照](../forward_lidar/README.md#南线历史录包)

2026-12-28，NavLab 基线 `18729b9924fb4b368761f31f1f5202fa0c2d500b`。B 导出的三维地图保持原样。C4 从中提取一个平地栅格，每个新请求都由 Nav2 计算一条路径。下图的线是返回结果，未作为航线输入。

![单层静态规划结果](routes.png)

## 本轮测量

在同一次 map_server 和 planner_server 运行中，依次改变目标，再将起点换成 [03 定位复测](../bbs_initialization/README.md)中 50.7 s 的 GICP 位姿。仅取地图系 XY，忽略高度和朝向。要求地图及轨迹摘要一致、同戳配准状态为 accepted。固定起点为 (0.05, 0.05) m，定位起点约为 (21.515, −19.102) m。没有输入仿真真值或采集航点。

| 请求 | 目标 XY，m | 直线长度，m | 规划长度，m | 路径点数 | 至障碍格，m | 至未知格，m |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| [固定起点到入口前](entrance.csv) | 33.05, 0.85 | 33.01 | 33.34 | 331 | 0.566 | 0.611 |
| [固定起点绕障](detour.csv) | 28.05, −11.95 | 30.46 | 31.45 | 281 | 0.660 | 0.831 |
| [03 定位起点到入口前](gicp.csv) | 33.05, 0.85 | 23.05 | 23.90 | 208 | 0.588 | 0.607 |

- 后两组起终点直线都经过障碍格。沿返回的折线每隔至多 1 cm 采样，三条路径均有 0 个非空闲采样点。表中距离从采样点量至最近对应方格，尚未扣除圆形半径。按折线采样间距再减 0.005 m 即为保守下界。仅检查返回折线，首尾与请求点有栅格偏差。固定起点偏差 7.07 cm，定位起点偏差 9.94 cm，三组终点均偏差 7.07 cm。
- 另外两组目标分别位于障碍格 (15.05, 1.05) 和未知格 (41.05, −5.95)。两次动作均中止，返回 206，路径为空。原始格类型由投影图确认，单看动作错误码无法区分这两种情况。
- [完整测量结果](paths.json)含起点来源、时间和轨迹摘要。[栅格统计](grid.json)含地图摘要。固定起点初测、增加定位起点后的复测及重复验证分别归档于本机 `data/navigation/20261228-c4/{first,second,repeat}/`。后两次的 PGM、YAML、JSON 和路径 CSV 逐字节一致。

## 拱门为什么能过

[投影代码](../../../experiments/navigation/grid.py)只按高度筛点。某格有地面回波且在障碍高度带内没有点，就可作为候选空地。门柱会占据两侧，较高的拱顶在投影时被滤掉。规划器再按圆形半径和膨胀代价选路。它没有识别“门”，也没有读取拱门模型或净高。蓝线从三座门中间通过，原采集航点只穿第一座。

![点云拱门截面与路径覆盖范围](arches.png)

[独立复核脚本](../../../experiments/navigation/arches.py)在规划结束后回查 04 点云。取 map 系 x 约为 5、15、25 m 的三个截面，各向前后取 0.35 m。以门中间地面回波的中位数为局部地面，按到入口路径折线的水平距离筛选半径 0.30 m 内的点。统计其中高于地面至少 0.12 m 的最低回波，并用门柱低段到路径的最近水平距离减去半径计算侧余量。见[截面测量](arches.json)。

| 拱门 | 路径中心 Y，m | 柱间观测宽度，m | 路径范围内最低上方回波，m | 最近侧余量，m |
| --- | ---: | ---: | ---: | ---: |
| 1 | 0.20 | 2.03 | 1.95 | 0.50 |
| 2 | 0.30 | 2.07 | 1.88 | 0.42 |
| 3 | 0.20 | 2.08 | 1.94 | 0.53 |

[仿真世界](../../../src/navlab_simulation/worlds/building_full.sdf)引用的本地 `legbot/BuildingFull/model.sdf` 中，三座门的柱中心距均为 2.50 m，柱宽 0.38 m，设计净宽 2.12 m。拱顶正中底边高 2.18 − 0.22/2 = 2.07 m，两侧向下倾斜。第二座门的路径最偏，扫过的最低回波距地约 1.88 m。模型只用于事后对照，点云测量还受采样和建图误差影响。

**适用限制**　0.92 m 是人工选定的障碍筛选上限，0.30 m 是假设半径。当前[仿真载体](../../../src/navlab_simulation/models/lidar_platform/model.sdf)没有四足机体碰撞体。实际应以机身、雷达及附件的最大扫掠范围，计入步态起伏、俯仰、横滚与定位误差后核验。固定高度带可能漏掉低矮凸起、悬挂物或未观测障碍。缺少头顶回波也无法证明净空充足。

## 数据流和复现

1. 用现有地图校验器读取 `maps/building_full/v001`。04 的 Point-LIO 点云共 2,509,225 点。按固定参考地面 z = −0.67 m 投影，±0.09 m 内有地面回波可标空闲，距参考地面 0.12～0.92 m 的点优先标障碍，其余未知。只近似室外平地和一楼入口。栅格 660 × 340，分辨率 0.10 m，左下角 (−7, −23) m。PGM 按图像行序翻转 Y。
2. `map_server` 以 `map` 坐标系发布 `/map`，使用可靠、transient local 订阅 `nav_msgs/msg/OccupancyGrid`。对照原始投影逐格验证 154,828 个空闲格、7,196 个障碍格和 62,376 个未知格。检查原点、方向和分辨率。
3. [规划配置](../../../experiments/navigation/planner.yaml)使用 SmacPlanner2D、静态层及膨胀层，膨胀半径 0.65 m，禁止穿越未知格。膨胀半径表示代价影响范围。动作 `nav2_msgs/action/ComputePathToPose` 显式指定 `use_start=true`，起终点采用 map 系米制坐标和单位四元数。临时静态 TF `map → planner_fixture` 供代价地图启动使用。全程无控制器、无速度输出。

测试环境为断网 ROS 2 Jazzy 开发容器，工作区只读，Nav2 map_server、planner_server 和 Smac 插件均为 1.3.14，SciPy 1.11.4。运行依赖来自[项目镜像](../../../.devcontainer/Dockerfile)。在独占的隔离容器内，从仓库根执行，输出目录须为新路径。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
study=experiments/navigation
python3 -m unittest discover -s "$study" -p test_grid.py
out=$(mktemp -d)/study
python3 "$study/run.py" "$out" --replay data/localization/audit_bbs_1798379491752-auto
echo "$out"
```

省略 `--replay` 只跑固定起点四组。制图需要 NumPy、Pillow 和 Noto Sans CJK 字体。本轮在宿主机从仓库根执行 `python3 experiments/navigation/plot.py <输出目录>` 和 `python3 experiments/navigation/arches.py <输出目录>`。容器与宿主机使用共享输出目录时，传入各自看到的路径。

## 选型和下一步

- 同层先用 [Nav2 SmacPlanner2D](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/README.md)。现有开发镜像已经包含所需组件，静态地图与规划可以分别验证。局部地形分析与跟踪可参考 [CMU Go2 栈](https://github.com/jizhang-cmu/autonomy_stack_go2)，未知环境探索时再评估 [FAR Planner](https://github.com/MichaelFYang/far_planner)。
- 跨层保留 [PCT Planner](https://github.com/byangw/PCT_planner) 作为分层点云方案对照。04 的前端轨迹在 161.5 s 与 220.1 s 的机体位置水平相距约 0.11 m，高差却约 1.39 m。一张二维栅格无法区分这两处。后续需要区分可通行表面与层间连接，路线仍按目标求解。本轮只实测 Nav2。
- 先在 Gazebo 隔离[仿真桥](../../../src/navlab_simulation/config/bridge.yaml)真值 `odom → lidar_link`，使用[前端](../../../src/navlab_localization/scripts/frontend_node.py)与[定位器](../../../src/navlab_localization/scripts/localization_node.py)发布的 `map → odom → base_link`。以仿真时钟检查定位状态与时效，验证 RViz 换目标、路径刷新、失去定位后暂停规划，再评估闭环跟踪及动态避障。本次没有验证在线 TF、导航控制、跨层或实机。
