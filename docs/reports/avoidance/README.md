# Gazebo 平地避障与中途改道

2027-01-02 · NavLab `cf737a2` 加[平台接口 v1](../../platform_interface.md)和[闭环实验 v1](../../../experiments/navigation/live.py)。使用 BuildingFull 默认起点、倒装雷达 0.50 m、带噪声 IMU 和 [04 的 Point-LIO 地图](../navigation_04/grid.json)。目标为地图系 (16.05, −12.45) m。静止起步，未给初始位姿和中间航点。起点至目标的直线扫过 4、11 号圆柱。

![两次独立运行的真值轨迹。灰蓝线是无箱对照，穿过后来放箱处。绿线为加箱后实际绕行轨迹，橙色为箱子。](routes.png)

## 两次实测

| 条件 | 规划次数 | 实际行程 | 仿真用时 | 终点 XY 误差 | 最小侧向余量 | 定位更新接受数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [无箱对照](baseline.json) | 1 | 21.46 m | 35.7 s | 6.18 cm | 56.9 cm | 37/37 |
| [途中加箱](crate.json) | 2 | 23.16 m | 38.3 s | 6.60 cm | 56.6 cm | 39/39 |

加箱复测从第一个速度指令起计时。4.00 s 时，测试脚本请求 Gazebo 在地图系 (9.4, −5.9) m 放置 1.4 × 1.4 × 1.2 m 的静止箱体。4.239 s 的扫描首次在箱体附近新增 39 个障碍格，触发重新规划。4.30 s 下发新路径的第一条速度。0.30 s 包含生成场景物体与等待下一帧的时间，不能当作纯算法耗时。无箱对照的中心线确实穿过箱体占地。加箱后绕到 7 号圆柱南侧，比对照多走 1.70 m，多用 2.6 s，距箱子最近的机身边缘约 2.32 m。

两次均按 50 Hz 反馈交替间隔 40、60 ms 发送指令，平均 20 Hz。初测 [run1](first.json) 按至少 50 ms 的间隔发送，实际每 60 ms 一次，绕行 23.16 m，38.4 s 到达，误差 6.42 cm。后续改为累计调度时刻，另存 run2、run3。用时包含最后连续十个控制周期的停稳确认。

## 如何做决策

1. Point-LIO 接收雷达、IMU。3D-BBS 自动初始化，GICP 持续配准。控制器配对同戳的定位位姿和实时雷达点，用估计位姿把点云变换到地图系。仿真真值只写入评分记录。
2. 复用 [04 栅格](../../../experiments/navigation/grid.py)。地图地面参考高 −0.67 m，实时点取高出参考面 0.15 至 0.92 m 的范围，每个 10 cm 格单帧至少 3 点才新增占用。障碍只增不清。控制器没有接收箱体生成时间、位置、尺寸或模型数据。
3. [规划与跟踪](../../../experiments/navigation/avoidance.py)在室外测试范围使用八邻域 Dijkstra。未知和占用格不可走，候选中心与最近非空闲格中心至少相距 0.80 m。新占用格距剩余路径点不足 0.72 m 时重算路径。前视 0.85 m，速度上限 0.65 m/s，向平台下发机体系平移和偏航速度。这里使用独立实验控制器，原有 Nav2 静态实验保持原样。
4. 估计离目标小于 7.5 cm 时发零速，连续十个控制周期反馈各轴速度绝对值低于 0.001 m/s 或 rad/s 后结束。到达判定只考查位置。定位被拒、位姿和点云过期、平台状态异常或路径无解时请求零速。反馈中断由平台指令超时制动。

## 独立复核与边界

[评分程序](../../../experiments/navigation/score_live.py)按固定起点 (−26, 6) m、初始偏航 0 把世界系真值平移到地图平面。50 Hz 真值折线按不超过 1 cm 的间隔采样，与场景 SDF 中的圆柱、门柱、边界墙和新增箱体比较，再扣除 0.30 m 假设半径。两次最近处均在 4 号圆柱。复核采样间隔还可带来至多 0.5 cm 的折线距离误差。全程未离开室外地面，高度保持 0.50 m。

这是六自由度传感器载体的平面轨迹实验。未模拟四足机身接触、打滑或制动差异，未验证移动行人、障碍移除、死路恢复和多层通行。两次对照不构成成功率统计。

## 复现

开发容器内需要已构建的 NavLab、SciPy、GPU 渲染、[建筑资源](../../recording.md)和本机同摘要的 `maps/building_full/v001`。在空闲 ROS 域单独运行。实验自行拉起并退出仿真、前端和定位，目录必须未创建。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
out=data/navigation/20270102_avoid/repeat
python3 experiments/navigation/live.py "$out/base" --planner scipy --controller lookahead --no-smooth --baseline
python3 experiments/navigation/live.py "$out/box" --planner scipy --controller lookahead --no-smooth
for run in base box; do
  python3 experiments/navigation/score_live.py "$out/$run" /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
done
```

本机原始数据位于 `data/navigation/20270102_avoid/run{1,2,3}`。控制记录 `control.csv` 依次为反馈和配对时间戳（ns）、估计 X/Y/偏航、指令与施加的 vx/vy/wz、规划序号、控制有效标志、平台状态。`truth.csv` 为 ns 和世界系 XYZ、四元数 xyzw。`hits.csv` 为扫描时间戳及新增格中心 XY。`plans.json` 保存搜索所用扫描时间与地图系路径。复测时首次命中时间与选路可能略有变化。
