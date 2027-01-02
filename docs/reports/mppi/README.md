# Gazebo 绕障时的路径平滑与全向控制

2027-01-02 · 闭环实验 v2 · NavLab `cf737a2` 加工作区[平台接口 v1](../../platform_interface.md)和[实验控制器](../../../experiments/navigation/live.py)。沿用[原始加箱场景](../avoidance/README.md)，单独保存本轮数据。V1 至 V5 是本轮配置编号。

**本轮历史建议为 V5，当前默认配置见[MPPI 复测](../search/defaults.md)。** 保留八邻域 Dijkstra 选路，用 Nav2 MPPI Omni 根据当前施加速度预测接下来 2 秒的运动，再加旋转代价。首轮相比 V1 多用 3.26 s，实际平移加加速度均方根降低了 65%，累计转向也略有下降。路径平滑可独立启用。本轮各组都绕到 7 号柱南面，没有验证窄缝通行。

![同一加箱场景中 V1 与 V5 的规划、实际轨迹、偏航速度指令和执行曲线](comparison.png)

## 首轮五种配置

| 配置 | 时间 s | 行程 m | 终点误差 cm | 最小机身余量 cm | 跟踪 RMSE cm | 累计转向 | 平移加速度 RMS m/s² | 平移加加速度 RMS m/s³ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| V1 原路径 + 前视 | 38.30 | 23.16 | 6.61 | 56.5 | 10.16 | 299° | 0.212 | 1.223 |
| V2 平滑 + 前视 | 38.36 | 23.18 | 6.45 | 56.9 | 10.77 | 302° | 0.203 | 1.288 |
| V3 原路径 + MPPI | 41.30 | 23.84 | 2.47 | 66.7 | 2.60 | 362° | 0.164 | 0.412 |
| V4 平滑 + MPPI | 40.70 | 23.85 | 1.19 | 66.5 | 2.70 | 362° | 0.167 | 0.481 |
| V5 原路径 + MPPI + 旋转惩罚 | 41.56 | 23.76 | 1.55 | 66.7 | 2.87 | 285° | 0.162 | 0.428 |

| 配置 | 改道路径最大折角 | 指令角加速度峰值 rad/s² | 指令超限次数 | 施加角加速度 RMS rad/s² | 每次控制平均 CPU ms | 控制耗时 P95 ms | 最长发令间隔 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| V1 | 45.0° | 4.51 | 41 | 0.450 | 0.115 | 0.198 | 60 |
| V2 | 13.9° | 2.93 | 20 | 0.437 | 0.133 | 0.223 | 80 |
| V3 | 45.0° | 0.69 | 0 | 0.153 | 1.463 | 2.237 | 60 |
| V4 | 17.4° | 0.54 | 0 | 0.165 | 1.532 | 2.502 | 100 |
| V5 | 45.0° | 1.00 | 0 | 0.161 | 1.428 | 2.182 | 80 |

- **路径与运动**　V2 消掉了部分折角和指令突变，但跟踪和实际平移加加速度均未改善。V3 保留 45° 折角，控制器提前选择可执行的连续速度，实际轨迹更贴近规划。V4 本次终点最接近目标，平移加加速度略高于 V3。
- **转向幅度与变化率**　V3 转得连贯，累计转角却比 V1 大。V5 只在 V3 的参数中增加权重 2.0 的 `TwirlingCritic`，降低对频繁旋转的偏好。该项惩罚旋转，未直接惩罚加加速度。没有训练策略或改动下位机。
- **控制与制动**　指令超限指相邻指令要求的偏航角加速度绝对值超过 1.5 rad/s²。五组的施加反馈均未超限。平台还以 0.6 m/s² 限制世界系平移速度矢量的变化。主动发零速会开始减速，停发要等最后一帧满 0.50 s，见[断流实测](../platform.md)。本轮到点主动发零速并等反馈停稳。

## 重复测量

在首轮之后按 V3、V5、V3、V5 的顺序再跑四次。九次均有一次改道、停稳并通过几何复核，定位更新全部被接受。每次经过 7 号柱所在的 X = 6.5 m 附近时，机身中心 Y 在 −9.07 至 −8.79 m 之间，位于柱心 Y = −6.8 m 以南。

| 第一次与两次复测 | 累计转向 | 用时范围 s | 最小余量范围 cm | 平移加加速度 RMS 范围 m/s³ | 指令超限 |
| --- | --- | ---: | ---: | ---: | ---: |
| V3 | 362.1°、360.5°、358.6° | 41.30–41.40 | 66.6–66.7 | 0.412–0.504 | 均为 0 |
| V5 | 285.4°、285.0°、287.4° | 41.48–41.56 | 66.1–66.7 | 0.418–0.428 | 均为 0 |

三次均值中，旋转惩罚使累计转向从 360.4° 降至 285.9°，减少约 21%，用时增加 0.15 s。两组平移加加速度范围重叠，所以本轮只把减少累计转向作为添加旋转代价的依据。V1、V2 和 V4 各测一次。以上同场景复测不能推算其他场景的成功率。

## 接入与测量

1. 每次单独启动 Gazebo Sim 8.11、BuildingFull、Point-LIO、3D-BBS 和 GICP。使用 04 的 `building_full/v001` 地图，点云摘要见[栅格记录](../navigation_04/grid.json)。起点在地图原点附近，目标 (16.05, −12.45) m。第 4 s 请求在 (9.4, −5.9) m 放入 1.4 m 见方的静止箱体。使用同戳点云与估计位姿添加占用，原路径被挡后重算。仿真真值与模型几何仅用于事后评分。
2. [独立扩展](../../../experiments/navigation/nav2_trial/bridge.cpp)通过 pluginlib 在进程内加载 Jazzy 插件。共用地图系位姿、10 cm 栅格和路径。未启动 Nav2 的完整导航服务或行为树。[代价图](../../../experiments/navigation/plugins.py)将未知和占用记为 254，距其中心 0.30 m 内记为 253，向外按指数衰减至 1.4 m。直接填充代价图会让 CostCritic 报未找到 InflationLayer 的错误日志。本实验使用圆形代价检查，未验证优化的非圆形足迹检查。Constrained Smoother 每次处理整条路径，独立校验端点、范围和沿线距非空闲格中心至少 0.72 m。首轮四次含平滑的路径准备耗时 16.3 至 18.0 ms，不含校验。
3. [插件配置](../../../experiments/navigation/nav2_trial/params.yaml)设每次采样 1,000 条轨迹，每条 40 步、步长 0.05 s。MPPI 读取 `base_link` 下的平台施加速度，预测模型按轴约束加速度，与平台的合矢量约束仍有差异。指令合速度和偏航速率分别限至 0.65 m/s 和 0.65 rad/s，约 20 Hz 发送。距目标小于 7.5 cm 时请求零速，连续十次反馈停稳后结束，只约束终点 XY。
4. [几何复核](../../../experiments/navigation/score_live.py)从 50 Hz 真值折线按至多 1 cm 采样，减去假设机身半径 0.30 m。用时包含停稳确认。[运动统计](../../../experiments/navigation/compare.py)对 50 Hz 真值偏航解缠后累加绝对变化量。平移以 10 Hz 等间隔抽取真值位置，二、三阶差分后对向量模长取均方根，包含起停。跟踪误差取同一采样点到当时已下发路径折线的最短距离。指令和反馈的角加速度按控制记录的实际时间差计算。
5. 计时仅包围每次有效的控制求解和适配，使用进程 CPU 时间和墙钟时间，不含建图、全局重规划、平滑和通信。发令间隔按反馈仿真时间统计。插件和感知共用 Python 主循环，平滑期间可能跳过反馈，不能只看求解时间判断实时性。各组按时间加箱，起步速度不同，首次重规划起点可相差约 0.8 m，路径和新占用格也会变化。不能把全部净空差异归因于控制器。
6. 载体没有四足步态、关节、接触和打滑模型。只在一个平地场景测试了静止障碍，未评估动态行人、窄缝或实机制动。尚未改动正式导航节点或默认控制方式。

## 复现

在已准备好[原实验环境](../avoidance/README.md#复现)的 Jazzy 容器中运行。另需 CMake、pybind11-dev 2.11.1、PyYAML、Nav2 Core、MPPI Controller 和 Constrained Smoother 1.3.14。独立构建目录加入 Python 搜索路径。选择空闲 ROS 域和未用的输出目录。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -e
export ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
root=data/navigation/20270102_mppi/repeat
nav=experiments/navigation
cmake -S "$nav/nav2_trial" -B "$root/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$root/build" -j2
export PYTHONPATH="$PWD/$root/build:$PYTHONPATH"
sed 's/PreferForwardCritic\]/PreferForwardCritic, TwirlingCritic]/' "$nav/nav2_trial/params.yaml" > "$root/turn.yaml"
printf '      TwirlingCritic:\n        cost_weight: 2.0\n' >> "$root/turn.yaml"

run_trial() {
  local folder="$root/$1"
  shift
  python3 "$nav/live.py" "$folder" --planner scipy "$@"
  python3 "$nav/score_live.py" "$folder" /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
}
run_trial v1 --controller lookahead --no-smooth
run_trial v3 --mppi
run_trial v2 --controller lookahead --smooth
run_trial v4 --smooth --mppi
run_trial v5 --mppi --nav2-params "$root/turn.yaml"
for suffix in b c; do
  run_trial "v3$suffix" --mppi
  run_trial "v5$suffix" --mppi --nav2-params "$root/turn.yaml"
done
python3 "$nav/compare.py" "$root"/v[1-5] "$root"/v[35][bc] > "$root/results.json"
```

[完整统计](results.json)对应本机 `data/navigation/20270102_mppi/`。原始控制与真值列定义沿用[上一轮归档](../avoidance/README.md#复现)。新增 settings.json 保存开关，timing.csv 为反馈时间戳、墙钟耗时、进程 CPU 耗时，单位均为 ns。插件组的 plugins.json 保留参数文本、平滑前路径、准备耗时和可选净空校验结果。回放 comparison.mp4 以第一条指令对齐，箱子在各自扫描首次命中时显示。
