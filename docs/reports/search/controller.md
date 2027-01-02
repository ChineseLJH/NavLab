# 同路径对照，前视与 MPPI

2027-01-02 · NavLab `fd51f41` 工作区，跨层评分 v3。在[跨层控制 v2](README.md#跨层控制)的基础上补跑前视组，并对上一趟成功停稳的 MPPI 组使用相同代码重新评分。两组各一趟。未计入 MPPI 早期缺少终点限速而越过目标的试跑。

两组从室外到四楼主厅均停稳。相同的平面限速下，前视的速度指令更接近上限，跟踪更紧。MPPI 的偏航速度指令变化更缓。两者累计转向只相差约 0.4°，前次跨版本对照的累计转向差异无法单独归因于 MPPI。

![横轴按共同路径进度对齐，展示每半米的跟踪偏差 P95 和平均水平速度指令。](controller.png)

| 指标 | [同限速前视](lookahead_review.json) | [MPPI Omni](mppi_review.json) |
| --- | ---: | ---: |
| 到达并停稳 s | 123.20 | 157.30 |
| 仿真真值行程 m | 78.11 | 80.06 |
| 定位更新接受数 | 124/124 | 158/158 |
| 平均水平速度指令 m/s | 0.632 | 0.504 |
| 同一参考线跟踪偏差 P95 cm | 8.04 | 14.02 |
| 最大跟踪偏差 cm | 11.67 | 21.27 |
| 地图系估计终点误差 cm | 6.12 | 6.38 |
| 指令偏航角加速度绝对值 P95 rad/s² | 2.63 | 0.40 |
| 真值累计偏航变化 ° | 1413.85 | 1413.46 |
| 真值水平加加速度 RMS m/s³ | 1.49 | 3.21 |
| 控制计算墙钟 P95 ms | 0.40 | 2.50 |
| 最小估计圆柱侧向余量 cm | 14.88 | 10.31 |
| 低于 20 cm 余量的相邻定位线段数 | 42 / 1232 | 2 / 1573 |

室外和跨层的[弯道轨迹叠图与净空对照](paired.md)另列。

## 控制差异与测量口径

- 两组使用同一北线地图、同一仿真起点、相同分段平滑配置，712 点参考线长 81.688 m，reference.csv 的 SHA-256 一致。控制周期约 50 ms。均要求定位和同戳里程计有效，平面合速度上限 0.65 m/s，偏航上限 0.65 rad/s。两组共用[升降、限速和到达处理](../../../experiments/navigation/tower_plugins.py)。定位与控制均未使用仿真真值。
- [前视](../../../experiments/navigation/tower.py)根据投影进度前方 0.48 m 的三维目标、位姿和航向差直接生成指令。本组只取其 vx、vy、wz 送入公共处理，原默认模式仍自行控制升降。前视计算不读取速度估计或局部代价。
- [MPPI](../../../experiments/navigation/nav2_trial/params.yaml)使用平面位姿、里程计差分速度、当前参考段和按高度截取的静态代价图。每轮采样 1000 条、每条 40 步、每步 0.05 s，评估加速度约束、栅格代价和跟踪等目标。沿用 V4 参数，未开旋转惩罚。代价图直接填充，仍有缺少 InflationLayer 的日志，仅验证圆形代价。
- [评分](../../../experiments/navigation/score_tower.py)按每个不同定位时间戳取一次三维偏差。平均速度取每次发令的水平模长，含停车确认。角加速度用相邻偏航速度指令差除实际时间差，反映请求变化。水平加加速度按 10 Hz 真值位置三阶差分，反映载体运动。控制计时含分段选择、控制计算与输出适配，排除投影、离线平滑与通信。
- 以估计轨迹在已建点云中扫掠假设圆柱，中心距离减去 0.30 m 得侧向余量。两组均未全程满足规划预留的 20 cm。相邻线段可连续，不等同于独立事件次数。该测量不能证明实体碰撞安全。固定路线无新增障碍，无法比较在线绕障能力。实机步态、动态避障与跨层重规划均未验证。

## 复现

在[原容器和插件环境](README.md#复现)中设置好 nav、root、独立 ROS 域与 PYTHONPATH 后执行。保留原数据，以下输出目录需未使用。

```bash
python3 "$nav/tower.py" "$root/lookahead" --smooth-lookahead
python3 "$nav/tower.py" "$root/mppi" --nav2 --legacy-costs
cmp "$root/lookahead/reference.csv" "$root/mppi/reference.csv"
python3 "$nav/score_tower.py" "$root/lookahead"
python3 "$nav/score_tower.py" "$root/mppi"
```

本次输入为 `data/navigation/20270102_controller/lookahead1` 和 `data/navigation/20270102_search/tower2`。用 `--output` 指定新评分文件可避免改动原始结果。plugins.json 新增 controller，旧版缺省按 mppi 读取。lookahead.csv 沿用 mppi.csv 的时间、段号和里程计速度列。评分新增参考线摘要、控制器名称、调用次数、P95 求解时间、平均水平速度指令和偏航指令变化率。MPPI 保留旧计时字段。
