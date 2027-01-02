# 已建图下从室外在线跟踪到四楼

2027-01-02 · NavLab `fd51f41` 加[跨层跟踪 v1](../../../experiments/navigation/tower.py)和[独立评分](../../../experiments/navigation/score_tower.py) · [结果与输入摘要](results.json) · [原始 PCT 路径](../auto_floors/loops.md)

新启动的 Gazebo 雷达载体从室外起点进入西侧楼梯，经二楼南廊和三楼东侧通道，进入四楼主厅并停稳。固定的 712 点路径来自北线逐层绕行的融合图，沿途用新扫描和 IMU 在线定位。仿真真值单独记录，控制和到达判断只使用估计位姿。未提供定位初值、中间航点或真值反馈。

![四层俯视轨迹与仿真高度。蓝线为已规划路径，绿色为新一趟仿真真值，橙色标出终点。](route.png)

## 实测与边界

| 路径阶段 | 从第一条有效指令算起 | 仿真雷达中心高度 |
| --- | ---: | ---: |
| 室外起点 | 0 s | 0.50 m |
| 二楼平台 | 21.1 s | 1.96 m |
| 三楼平台 | 54.8 s | 3.47 m |
| 四楼平台 | 94.6 s | 4.93 m |
| 四楼主厅停稳 | 110.2 s | 4.93 m |

阶段按跟踪弧长首次越过原路径索引 135、357、624 的时刻划分，末行是停车确认结束。规划折线长 82.68 m，50 Hz 真值累计 78.84 m。跟踪器前视会切过栅格折线的拐角，未要求逐点经过。1,102 个不同时间戳的估计位置到当前路径段的三维距离 P95 为 6.30 cm，最大 13.94 cm。111 次定位更新均接受，2,200 个控制周期中，首次启动后没有因位姿过期或定位失效而请求停车。单次运行不能代表成功率。

**到达判据和外部核验分开报告。** 地图系估计终点距目标 3.17 cm。Gazebo 世界系终点为 (13.642, −0.028, 4.934) m，末 25 帧距末位置最大 0.053 mm。按建图首个同戳位姿把原路径一次性对齐到世界系，目标 XY 为 (13.610, 0.030) m，与实际终点水平相差 6.66 cm。一次对齐得到的目标 Z 为 4.764 m，保留原图累计高度偏差。按四楼地面 4.44 m 加 0.50 m 安装高度，名义雷达高度为 4.94 m。两种高度参考应分开看待。

**本次验证范围**为在线定位和固定跨层路径跟踪。使用自由载体的 `direct` 模式模拟升降，未接入步态、机身碰撞、动态避障或跨楼层重规划。平地平台 v1 只接受平面速度。[室外加箱实验](../avoidance/README.md)另用平面栅格，新增占用接近剩余路径时，从当前位姿重新搜索至原目标，搜索边界是该片室外试验区。目前[默认 MPPI](../search/defaults.md)用于局部速度选择。

## 控制和复现

1. 地图 `north_loops_50/v001` 从原融合阶段原样导出，摘要和变换与 PCT 输入一致。将地面路径各点 Z 加 0.50 m 得到雷达参考轨迹。只在本轮输出目录中设置起点 (3.21, 8.45, 0.50) m 和偏航 −0.257 rad。
2. Point-LIO 接收 10 Hz 倒装雷达和带噪声 IMU，3D-BBS 从静止扫描初始化，GICP 按 1 Hz 更新。首轮 run1 启动时前两次扫描之间尚无 IMU 数据，前端退出，未运动。run2 先启动 IMU 桥接，在仿真时钟约 2 s 后启动雷达转轴，保留前端的同步检查。
3. 用仿真时钟约 20 Hz 控制。在上次进度附近向后 0.30 m、向前 0.75 m 的范围选择相交的三维线段，投影到最近线段，进度只前进。向前看 0.48 m，机体系线速度上限 0.80 m/s，偏航速度上限 0.75 rad/s。位姿过期 350 ms、状态过期 1.6 s 或定位未接受时请求零速。偏离局部路径超过 0.60 m 时终止。剩余弧长小于 0.20 m 且距目标小于 0.075 m 时发零速，连续 20 个周期满足后退出，真值停车由事后评分另验。

在已构建的 Jazzy 容器、可用 GPU 渲染和 BuildingFull 资源下，保留本机原始 `data/navigation/20270102_north_loops_v2/pct` 和建图归档。首次建立这版地图时在仓库根目录执行下列命令，已有相同版本时跳过导出。

```bash
./navlab.sh maps export data/mapping/building_full_north_loops_inverted_h50cm_ascent_noisy/20270101_171014_934632/fusion north_loops_50
```

在容器内使用空闲本机 ROS 域和新目录运行。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=202 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
out=data/navigation/20270102_tower/repeat
python3 experiments/navigation/tower.py "$out" --controller lookahead --no-smooth
python3 experiments/navigation/score_tower.py "$out"
```

本次运行目录为 `data/navigation/20270102_tower/run2`。控制 CSV 各列为仿真时间和位姿时间（ns）、地图系 XYZ 和四元数 xyzw、弧长和路径偏差（m）、机体系 vx、vy、vz（m/s）和 wz（rad/s）、定位可用标志。真值 CSV 为仿真时间（ns）和世界系 XYZ、四元数 xyzw。配准 CSV 为时间（ns）与接受状态。
