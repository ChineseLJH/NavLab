# 只看 A* 与 Constrained Smoother 的规划路径

2027-01-02 · NavLab `fd51f41` 加[离线对比脚本](../../../experiments/navigation/compare_smoothing.py)，Jazzy Nav2 1.3.14，[结果记录](smoothing.json)。两次离线复算的五份路径 CSV 逐字节一致。纯平滑实验未启动 Gazebo、前视或 MPPI。后文另加[MPPI 闭环轨迹叠图](#叠加-mppi-跟踪轨迹)。图中橙色是原始路径，蓝色是平滑器直接输出。大折角按相邻两条边在 XY 平面的方向变化绝对值 ≥30° 统计，长度按室外 XY、跨层 XYZ 计算。

| 场景 | 路径 | 长度 m | 大折角数 | 最大折角 | 同序点最大水平位移 cm |
| --- | --- | ---: | ---: | ---: | ---: |
| 室外加箱 | A* | 21.92 | 25 | 45.0° | 0 |
| 室外加箱 | 纯平滑 | 21.69 | 0 | 13.5° | 4.92 |
| 室外到四楼 | PCT A* | 82.68 | 157 | 45.0° | 0 |
| 室外到四楼 | 纯平滑 | 81.13 | 7 | 45.0° | 6.33 |
| 室外到四楼 | 平滑后复核回退 | 81.69 | 77 | 45.1° | 5.94 |

## 室外加箱

![室外全程与两处折角放大](smooth_outdoor.png)

从 `data/navigation/20270102_search/box1` 的 ground.pgm 和 hits.csv 恢复 5.5 s 重规划快照，A* 重算结果与 plans.json 第二条路线的 192 个点逐一匹配。[搜索对照](README.md#直接输出路径)用的是另一趟旧版加箱快照。这里固定同一条改道路线，平滑前后与最近非空闲格中心的距离从 0.860 m 增至 0.885 m。右侧每格 10 cm，能看到大幅转向分散到了多个小折角上。

## 室外到四楼

![跨层四段概览与二楼、四楼转角放大](smooth_tower.png)

上排按行程分为四个视图，各自缩放。实际计算按每段最多 90 条边分 8 段，固定端点，逐点保持原地面 Z，只平滑 XY。使用 `maps/north_loops_50/v001` 和 `data/navigation/20270102_north_loops_v2/pct` 的 grid.npz 与 712 点 1to4.csv。剩余大折角位于接缝点 90、540 和第 5 段的 362、363、364、369、373 号点，从 0 计数。

- **分段代价图**沿线以不超过 1 cm 的间距采样。第 2、3、4、6 段共进入 5 个禁行格。左下图 A 显示平滑线切入格角。禁行格还受支撑面高度、未知区域和通行代价限制，不能据此断定碰到了墙。
- **三维点云**按假设圆柱对折线逐边扫掠，三条路径在机身高度范围内到地图点的最小水平中心距均为 0.50044 m，刚超过 0.30 m 半径加 0.20 m 余量的门槛。这项检查无法验证实机躯体和跟踪偏差。
- **复核后参考线**沿用[跨层适配](../../../experiments/navigation/tower_plugins.py)的整段回退，八段各保留平滑位移的 100%、25%、12.5%、6.25%、100%、75%、100%、100%。按雷达高度换算后与 `data/navigation/20270102_search/tower2/reference.csv` 逐点相差不超过 1 µm。整段回退让部分锯齿重新出现，实际参考线保留 77 个大折角。图中的蓝线仅用于分析。

## 叠加 MPPI 跟踪轨迹

另见[同时叠加自写前视与 MPPI](paired.md)，室外两组固定同一套参考线。

橙线和蓝线分别显示 A* 原路、纯平滑输出。放大图的黑色虚线是控制器收到的参考线。紫线记录了载体运动，不能当作 MPPI 的候选轨迹或全局规划。每张图的几条线均取自同一趟实验或由该趟输入复算。

![室外加箱后同一趟 A*、平滑参考线与 MPPI 真值轨迹](track_outdoor.png)

**室外**　2027-01-02 新跑 [box_mppi1](box_mppi.json)，Gazebo BuildingFull 加箱场景，使用上述工作区、默认 A* 和[原 V4 插件配置](../mppi/README.md#接入与测量)。4 s 请求加箱，4.219 s 首次观察并重规划，4.34 s 开始按新路线发令。此次改道点 (1.55, −0.05) m 与上文 box1 的 (2.35, −0.25) m 不同，图中用本次 plugins.json 中第二条原路与 plans.json 中对应的平滑线。200 点路径由 22.80 m 缩至 22.53 m，≥30° 折角由 29 个降至 0 个。平滑线通过复核并直接送入 MPPI。

紫线取切换到第二条路线后的 50 Hz 仿真真值，减去场景起点 (−26, 6) m。全程含改道前用时 40.74 s，行程 23.85 m，终点误差 2.21 cm。按 10 Hz 真值到当时生效的路径统计，全程 XY 跟踪 RMSE 为 2.69 cm。最近为 4 号柱，扣除半径 0.30 m 后几何余量 66.78 cm。沿用直接填充的代价图，日志报告缺少 InflationLayer，使用圆形检查，未验证非圆形机身。

![室外到四楼的纯平滑、复核参考线和 MPPI 地图系轨迹](track_tower.png)

**跨层**　复用[同路径对照](controller.md)中的 tower2 记录，未再跑一趟。取 control.csv 中有效且按定位时间去重的地图系估计 XY，按三维弧长进度分段，以免混入上下楼重叠区域。左下 A 处平滑位移只保留 25%，右下 B 处保留 100%。全程三维跟踪偏差 P95 为 14.02 cm，耗时 157.30 s，已在四楼停稳。跨层使用定位估计和三维 P95，室外使用真值和二维 RMSE，不能直接比较这两个数值。

放大图按改道后路径或跨层路径从零计数。室外 A、B 分别取 22–30、94–104 号点，以距端点最近的真值样本截取。跨层 A、B 取 145–149、673–683 号点，按记录进度首次达到对应弧长截取。计算紫线各样本到虚线的最短 XY 距离时，参考线两端各多取两个点。四处局部最大值依次为 2.18、6.12、12.66、9.47 cm。

## 复现

按[插件构建说明](README.md#复现)准备 Jazzy 容器和 PYTHONPATH。保留上面的本地归档及 tower2 的 plugins.json，使用[原参数](../../../experiments/navigation/nav2_trial/params.yaml) `w_smooth=200000`、`w_dist=10`、`w_cost=0.015`、`w_curve=0`。从仓库根目录运行，传入不存在的输出目录。

```bash
python3 experiments/navigation/compare_smoothing.py data/navigation/20270102_smoothing/repeat
```

本次记录在 `data/navigation/20270102_smoothing/v2`。无表头 CSV 以米为单位，outdoor_raw 和 outdoor_smooth 存场景平面 XY，tower_raw、tower_smooth 和 tower_checked 存 map 系地面 XYZ。results.json 记录配置摘要、几何统计、分段回退系数和禁行格中心坐标。`turns` 统计超过 0.00001° 的所有转角，表中用 `sharp` 统计大折角。


补跑室外闭环时，在同一插件环境中使用独立 ROS 域，按[原场景要求](../avoidance/README.md#复现)准备仿真。下列目录和输出文件需尚未使用。

```bash
nav=experiments/navigation
out=data/navigation/20270102_smoothing/repeat_mppi
python3 "$nav/live.py" "$out" --planner astar --smooth --mppi
python3 "$nav/score_live.py" "$out" /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
python3 "$nav/compare.py" "$out" > "$out/motion.json"
```
