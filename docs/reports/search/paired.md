# 自写前视和 MPPI 跟踪同一路径

2027-01-02 · NavLab `fd51f41` 工作区，固定路线对照 v1。室外新跑两趟，跨层复核[已有两趟记录](controller.md)。每组各一趟，均到达并停稳。绿色方点线为前视，紫线为 MPPI，黑色虚线为共同参考线，橙色和蓝色保留[平滑前后](smoothing.md)的规划路径。全程轨迹接近，重点看放大图。

## 室外加箱

![同一条加箱改道路线上的前视和 MPPI 仿真真值](pair_outdoor.png)

| [全程评分](paired_outdoor.json) | 自写平面前视 | MPPI Omni |
| --- | ---: | ---: |
| 用时 s | 38.40 | 40.74 |
| 真值行程 m | 23.21 | 23.83 |
| 真值 XY 跟踪 RMSE cm | 10.49 | 2.73 |
| 真值终点误差 cm | 6.41 | 1.78 |
| 最小几何余量 cm | 57.02 | 66.63 |
| 水平加加速度 RMS m/s³ | 0.927 | 0.449 |
| 累计偏航变化 | 301.2° | 363.0° |
| 控制计算 P95 ms | 0.20 | 2.18 |
| A 处最大 XY 偏差 cm | 11.91 | 2.04 |
| B 处最大 XY 偏差 cm | 25.31 | 6.07 |

两组都用 BuildingFull 04 地图、Point-LIO、3D-BBS、GICP 和同一仿真平台。共用上轮 box_mppi1 的 184 点起步和 200 点改道参考线，已核对两组输出 XY 与输入逐点相等。两次均在起步后 4 s 请求加箱，由实时同戳雷达和定位更新占用。原路被挡后切到归档的第二条线，跳过在线搜索和平滑。整条线需通过当前栅格 0.72 m 距离检查，且当前估计位置距最近参考点不超过 0.20 m。此处验证控制跟踪，无法评价在线重规划。

前视和 MPPI 在 4.30、4.28 s 开始跟踪改道路线。触发时的定位分别约为 (2.34, −0.27) 和 (1.57, −0.05) m，各自进度和新占用格不同。图中只显示切换后的真值，表中全程指标包括起步和停稳。JSON 的 replan_pos 是归档改道路径首点，smooth=false 表示本轮没有再次平滑。按[原评分方法](../mppi/README.md#接入与测量)用 10 Hz 真值统计跟踪与平移，用 50 Hz 真值复核几何余量，扣除 0.30 m 半径。MPPI 日志仍提示缺少 InflationLayer，仅使用圆形代价检查。

[平面前视](../../../experiments/navigation/avoidance.py)瞄准前方首个距离至少 0.85 m 的点，在 B 处提前转向。MPPI 使用[原 V4 配置](../../../experiments/navigation/nav2_trial/params.yaml)，Jazzy Nav2 1.3.14，每周期采样 1000 条、每条 40 步、步长 0.05 s。两组上限均为 0.65 m/s 和 0.65 rad/s。

## 室外到四楼

![二楼转角与四楼主厅处的地图系定位轨迹对照](pair_tower.png)

| [跨层评分](controller.md) | 自写三维前视 | MPPI Omni |
| --- | ---: | ---: |
| 用时 s | 123.20 | 157.30 |
| 三维定位跟踪偏差 P95 cm | 8.04 | 14.02 |
| 全程最小估计侧向余量 cm | 14.88 | 10.31 |
| 低于 20 cm 余量的相邻定位线段 | 42 / 1232 | 2 / 1573 |
| A 处最大 XY 偏差 cm | 9.51 | 12.66 |
| A 处最小估计侧向余量 cm | 19.13 | 37.35 |
| B 处最大 XY 偏差 cm | 6.59 | 9.47 |

复用北线 `north_loops_50/v001`、`20270102_controller/lookahead1` 与 `20270102_search/tower2`。复核后的 712 点 reference.csv 逐字节相同，平面限速和升降逻辑相同。[三维前视](../../../experiments/navigation/tower.py)取前方 0.48 m 弧长目标，按三维进度跟踪。记录为地图系定位估计，跨层三维 P95 和室外二维 RMSE 不能横向比较。

二楼 A 处，前视有 2 个去重定位点落入中心为 (−0.89449, −36.32972) m 的 10 cm 禁行格，MPPI 有 0 个。对该窗口逐边做[圆柱扫掠](../../../experiments/traversability/footprint.py)，减去 0.30 m 半径后，前视局部最小余量低于预留的 20 cm。MPPI 在此处离障碍更远，全程最小余量却更小。两组均有余量不足的路段。禁行格、点云净空和真实碰撞是三种不同的判据，未验证实机躯体及步态。

放大图沿用[原窗口](smoothing.md#叠加-mppi-跟踪轨迹)。室外按第 22–30 和 94–104 号参考点的最近真值样本截取，跨层按第 145–149 和 673–683 号点的参考弧长截取，每个有效定位时间戳取第一帧。对截取的 XY 样本求到对应参考折线的最小距离，再取窗口最大值，参考线左右各扩两个点。局部净空按同窗口雷达 XYZ 减去 0.50 m 安装高度复核。

## 复现

在[原 Jazzy 实验环境](README.md#复现)准备插件、数据和空闲 ROS 域，保留历史输入。以下从仓库根目录运行，输出使用新目录。

```bash
nav=experiments/navigation
base=data/navigation/20270102_smoothing
ref="$base/box_mppi1/plans.json"
model=/datasets/Gazebo/models/legbot/BuildingFull/model.sdf
python3 "$nav/live.py" "$base/lookahead_repeat" --controller lookahead --replay-plans "$ref"
python3 "$nav/score_live.py" "$base/lookahead_repeat" "$model"
python3 "$nav/live.py" "$base/mppi_repeat" --replay-plans "$ref" --controller mppi
python3 "$nav/score_live.py" "$base/mppi_repeat" "$model"
python3 "$nav/compare.py" "$base/lookahead_repeat" "$base/mppi_repeat"
```

本次归档为 lookahead_fixed1 和 mppi_fixed1。固定路线仅供加箱实验，不能同时传入 --baseline、--smooth 或其他搜索算法。普通在线运行见[当前默认值](defaults.md)。
