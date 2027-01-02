# A* 与 Dijkstra 原始路径、室外到四楼分段控制

2027-01-02 · NavLab `fd51f41` 加室外搜索 v2、跨层控制 v2。保留[加箱旧版](../avoidance/README.md)、[平地控制对照](../mppi/README.md)和[跨层前视 v1](../tower/README.md)。本轮所有新数据存放在 `data/navigation/20270102_search`。

室外默认切换为 A*，加箱后重算至原目标。跨层仍用 PCT 原生 A*，新增可选的分段平滑和 MPPI。实跑到达四楼，累计转向降低，但耗时、跟踪误差和平移加加速度均增加，当时仍保留原三维前视作为跨层默认控制。后续两组已统一切换到[默认 MPPI](defaults.md)。

对比同一路径的[纯平滑结果](smoothing.md)和[叠加 MPPI 的局部放大图](smoothing.md#叠加-mppi-跟踪轨迹)。另见[自写前视与 MPPI 同路径叠图](paired.md)。

## 直接输出路径

![室外两条路径只差一格，四楼进入主厅的路段有明显分离。蓝色为 A*，橙色为 Dijkstra。](paths.png)

| 场景 | 搜索 | 长度 m | XY 折角数 | 最大折角 | 中位耗时 ms | P95 ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 室外起步 | 原 SciPy Dijkstra | 22.484 | 23 | 45° | 14.75 | 16.15 |
| 室外起步 | A* | 22.484 | 23 | 45° | 11.64 | 12.67 |
| 室外加箱重算 | 原 SciPy Dijkstra | 21.917 | 25 | 45° | 15.63 | 16.39 |
| 室外加箱重算 | A* | 21.917 | 27 | 45° | 10.24 | 11.28 |
| 室外到四楼 | PCT 零启发 Dijkstra 对照 | 82.657 | 127 | 45° | 30.12 | 36.90 |
| 室外到四楼 | PCT A* | 82.680 | 157 | 45° | 29.22 | 34.63 |

**室外**　[脚本](../../../experiments/navigation/compare_search.py)从上轮 V1 的原始栅格、命中格与规划记录恢复 1.2 s 和 5.5 s 两个快照。分别固定起点格心 (0.05, −0.05) 和 (2.35, −0.25) m，终点均为 (16.05, −12.45) m。每个时刻的历史路径均逐点复现。沿用 10 cm 栅格、八邻域、禁斜穿墙角、0.80 m 硬门槛、1.40 m 内净空惩罚。A* 的启发值为无障碍八邻域距离，最小边权乘数为 1。加箱后两条路径的加权代价均为 23.327，距非空闲格中心最小 0.860 m。192 个点中 145 个同序重合，其余相差一格。

[室外记录](outdoor.json)的时间覆盖距离场、搜索准备、求解和回溯，交替顺序预热 3 轮再测 30 轮。旧 SciPy 建稀疏图计算所有可达点。另在新实现中只关闭启发式、同样到目标出队即停，起步和重算中位分别为 33.56 和 35.76 ms。重算有效出队次数由 30,967 降至 4,954。该计数只比较新实现的两种模式。

**跨层**　[脚本](../../../experiments/navigation/compare_pct_search.py)使用北线融合图与原 grid.npz。固定 PCT 源码 `35cd73fd82bcd51bc538429294af7646b2a09815`，在输出目录独立编译两个版本，保留原生队列、层切换、代价和机身复核，对照组将启发项置零。A* 复现原 712 个 XYZ 点。两组原生目标代价均为 826.977，搜索内部使用量化高度，实际米制折线长度略有差异。相同代价可对应多条路线。图中同序差值按离散点索引计算，不能当作最短横向距离。

[跨层记录](pct.json)只计 C++ Search，排除地图构建、初始化与扫掠复核，交替预热 2 轮后各测 20 轮。两组耗时接近。A* 共出队 103,443 次，零启发组 92,202 次。上游用可变节点指针入堆，允许重复入队，这个统计包含重复项，不能当作独立访问的格数，也不能据此宣称理论最优。平地、跨层计时范围不同，限同一场景内比较。

**室外实跑**　[新 Gazebo 评分](box.json)使用默认 A* 和原前视，未开平滑和 MPPI。4 s 请求加箱，4.239 s 首次命中并触发重算，4.30 s 使用新路线发令。总用时 38.30 s，行程 23.15 m，终点误差 6.43 cm，扣除 0.30 m 半径后最小几何余量 56.58 cm，最近为 4 号柱。对照[历史 V1](../mppi/README.md)为 38.30 s、23.16 m、6.61 cm 和 56.5 cm。两次是独立仿真，按同一输入比较搜索应使用上面的快照。

## 跨层控制

下表同时改变路径、限速与控制逻辑。仅比较平面控制器时请看[同路径前视与 MPPI](controller.md)。

![分段平滑和 MPPI 的四层轨迹及高度曲线](tower.png)

| 单次实跑 | [原三维前视](previous.json) | [分段平滑 + MPPI](tower.json) |
| --- | ---: | ---: |
| 参考线长度 / 真值行程 m | 82.68 / 78.84 | 81.69 / 80.06 |
| 含停稳确认的仿真用时 s | 110.17 | 157.30 |
| 在线定位接受次数 | 111/111 | 158/158 |
| 估计位姿距原始 PCT 折线 P95 cm | 6.30 | 14.26 |
| 估计位姿距各自参考线 P95 cm | 6.30 | 14.02 |
| 地图系估计终点误差 cm | 3.17 | 6.38 |
| 按建图首帧对齐后的真值终点 XY 差 cm | 6.66 | 10.76 |
| 真值累计偏航变化 | 1642° | 1413° |
| 真值水平加加速度 RMS m/s³ | 2.24 | 3.21 |
| 估计轨迹扫掠到地图点的最小水平距离 cm | 42.28 | 40.31 |

1. 新老两组使用相同 `north_loops_50/v001`、固定 `1to4.csv` 和仿真起点。保留 0.50 m 雷达高度、Point-LIO、3D-BBS、GICP 和 20 Hz 控制。真值只在评分时使用。平移取 50 Hz 真值每五帧采样，按 0.1 s 做三阶差分，偏航按 50 Hz 解缠累计。路径偏差按不同时间戳的定位位姿在当前三维弧长附近投影。终点 XY 只按建图首帧对齐，保留地图漂移。
2. [插件适配](../../../experiments/navigation/tower_plugins.py)共用 PCT 地面、层间连接与机身掩码。每 90 条边分段，代价图向后扩 25 点、向前扩 35 点，截取距该段 2 m 内且与最近路径点地面高差不超过 0.17 m 的可行单元，其他位置置 254。每段单独平滑 XY，保持端点、点数、Z 和索引对应，按 1 cm 采样检查栅格，再按圆柱对三维地图逐边扫掠。无法满足约束时缩小平滑位移，仍失败则中止。[八段实际混合比](plugins.json)依次为 1、0.25、0.125、0.0625、1、0.75、1、1，最大水平移动 5.94 cm。
3. MPPI 仅接收当前段和前方额外 30 点，按弧长切换。采用[平地 V4 参数](../../../experiments/navigation/nav2_trial/params.yaml)，未加 V5 旋转惩罚。direct 没有平台施加速度反馈，按相邻 `/lio/odom` 位姿差分到当前机体系，匹配定位时间戳，间隔超 250 ms 视为不可用。订阅使用可靠队列深度 16。平面限速 0.65 m/s 和 0.65 rad/s，独立高度跟踪按当前指令速度前视 0.4 s，vz 限 0.35 m/s。参考线与控制器都不同，前视基线限速 0.80 m/s 和 0.75 rad/s，耗时差不能单独归因于 MPPI。MPPI 调用 3,127 次，含适配的墙钟 P95 为 2.50 ms。
4. 首轮 tower1 进入终点前仍约 0.5 m/s，短暂发零速后越过目标，又恢复前向速度，触发 0.60 m 偏离保护。tower2 在平面输出增加终点限速，取剩余弧长与水平目标距离的较大值乘 0.85/s。沿用距目标 7.5 cm 内连续 20 个控制周期零速和真值末 25 帧停稳检查。通过这一次不能推断成功率。
5. **跟踪时未全程保住规划余量。** 规划中心到地图点要求超过 0.50 m，包含假设圆柱半径 0.30 m 和余量 0.20 m。新一趟在 118.95 s 左右上四楼途中有两段估计位姿间的扫掠低于该门槛，扣除半径后最小只剩 10.31 cm。两趟都没有扫到假设半径以内。该指标仅相对已建点云，未验证真实躯干碰撞。代价图直接填充，CostCritic 报缺少 InflationLayer，使用圆形代价检查。跨层未插入新箱子，未验证跨层重规划。自由载体升降不代表四足步态。

## 复现

在已准备好[平地插件](../mppi/README.md#复现)、[跨层输入](../tower/README.md#控制和复现)和 PCT 固定源码的 Jazzy 容器内，使用空闲本机 ROS 域和新目录。搜索对照需 g++、Eigen3 以及历史 V1 加箱归档。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -e
export ROS_DOMAIN_ID=203 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
nav=experiments/navigation
root=data/navigation/20270102_search/repeat
cmake -S "$nav/nav2_trial" -B "$root/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$root/build" -j2
export PYTHONPATH="$PWD/$root/build:$PYTHONPATH"
python3 "$nav/compare_search.py" data/navigation/20270102_mppi/v1 "$root/flat1"
python3 "$nav/compare_pct_search.py" data/navigation/20261230_pct "$root/pct1"
python3 "$nav/live.py" "$root/box1" --controller lookahead --no-smooth
python3 "$nav/score_live.py" "$root/box1" /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
python3 "$nav/tower.py" "$root/tower2" --nav2 --legacy-costs
python3 "$nav/score_tower.py" "$root/tower2"
python3 "$nav/score_tower.py" data/navigation/20270102_tower/run2 --output "$root/previous.json"
```

跨层沿用 v1 CSV 格式。新增 reference.csv 为 map 系雷达参考 XYZ（m），plugins.json 记录参数与分段检查，mppi.csv 依次为仿真时间 ns、控制墙钟 ns、从零开始的段号与机体系估计 vx、vy（m/s）、wz（rad/s）。室外 settings.json 新增 planner，旧加箱归档按 scipy 理解。正式工程边界见[统一导航接口草案](../../../src/navlab_navigation/README.md#统一导航接口草案)。
