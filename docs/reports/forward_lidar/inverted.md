# 雷达倒装与竖装对照

[录包参数](README.md#北线录包与参数) · 北线上楼，180° 倒装与 90° 竖装向前，0.70 m，带噪声 IMU。[自动录制](../../recording.md)用 `./navlab.sh record-preset north_inverted_70 north_forward_up`。

[北线采集说明](README.md) · [传感器核查](inverted.json) · [路径结果](inverted_paths.csv) · [90° 后端对照](backend.md)

2026-12-30 · v5 · NavLab `ee3ba57` 加本次实验脚本。北线上楼 43 个航点，Gazebo 带噪声 IMU，均用 Point-LIO 0.30 m 前端体素、5 cm 地图体素，全帧归档，未接后端。每种安装单独建图，规划只读倒装图。两次起步静止时长和噪声样本不同。

## 安装与采集

[录制脚本](../../../experiments/forward_lidar/record.py)加 `--inverted` 仅将雷达和外壳相对载体绕 +Y 旋转 180°，原始点按 (−x, y, −z) 转回载体系，扫描原点不动。内置话题仍名为 /forward/points，写包为 /lidar/points，帧为 lidar_link。仿真 IMU 在载体系独立产生，未旋转。实机若内置 IMU 一起翻转，需按真实外参处理两种测量，不能沿用此处 IMU 不动的假设。

- 录包 `bags/building_full_north_inverted_ascent_noisy/`，行程 164.31 m。点云 2,096 帧、IMU 41,920 条，所有点云均有同戳 IMU 和真值，四个时序检查流未见缺样。静止加速度各轴标准差 0.00934～0.00969 m/s²，角速度 0.000774～0.000854 rad/s，去重力加速度峰值 0.639 m/s²。
- 实测载体系仰角 −52°～+7°。三段楼梯中心采样区从上方命中 800/800、880/880、800/800 格，与 90° 竖装相同。该统计使用真值投影的多帧回波，无法保证规划图每个位置都满足碰撞条件。
- 地图 `maps/building_full_north_inverted_ascent_noisy/v001/`，2,095 帧，2,137,801 点，已校验。源归档 `data/mapping/building_full_north_inverted_ascent_noisy/20261230_101102_232445/frontend/`。

## 同路线定位

以各自首个同戳真值位姿对齐。起步后指标从真值偏离起点 1 mm 算起，保留首帧对齐。二至三楼沿用[原采样窗口](body.md)。

| 指标 | 90° 竖装 | 180° 倒装 |
| --- | ---: | ---: |
| 全程位置 RMSE | 46.32 cm | 11.59 cm |
| 起步后位置 RMSE | 49.56 cm | 11.67 cm |
| 最大位置误差 | 84.94 cm | 24.38 cm |
| 终点位置误差 | 22.44 cm | 15.17 cm |
| 全程高度 RMSE | 6.73 cm | 9.58 cm |
| 二至三楼横向 RMSE | 61.02 cm | 5.70 cm |
| 三至四楼横向 RMSE | 58.69 cm | 7.24 cm |

二楼直廊从世界坐标约 (11.287, −4.437, 2.159) m 开始取 1 s。竖装 95.3～96.3 s 和倒装 68.1～69.1 s 真值 X 位移均为 1.19994 m，估计分别为 1.59706 和 1.20425 m。倒装保留水平方向环视，前向位移误差明显缩小，但高度误差增大。南线正装 04 的路线不同，仅作历史参考。

## 硬约束和失败条件

[规划脚本](../../../experiments/forward_lidar/plan.py)沿用 v3 参数和原点，独立生成倒装 PCT 图。默认机身半径 30 cm，侧向另留 20 cm，机身高度带离地 17～70 cm，地面请求高度容差 10 cm。下述坐标均在 04 初始雷达系。

- 原请求与原竖装图的 near 请求均仅室外到一楼入口成功。三楼原点代价 38.375，超过 20。四楼原点地面 3.602 m，与 3.78 m 的请求相差约 17.8 cm。
- 单独用倒装图的邻近有效目标诊断，室外、一楼、二楼保持原请求。三楼目标换到 (35.94247, −10.51536, 2.22266) m，四楼取原 XY 格的地面高度 (36.04247, −10.31536, 3.60156) m。17 cm 底部条件下，二至三楼双向通过，三至四楼搜索无路。一至二楼两向均有一条候选线段被连续碰撞检查拒绝，靠近 (33.36, −8.94, 0.67) m 时最近回波水平距约 48.6 cm，距要求差约 1.4 cm。单独减小侧向余量到 10 cm 也未打通全程。
- 保持诊断目标和 20 cm 侧向余量，只将机身底部改为离地 20 cm，顶部仍为 70 cm。相邻层双向 6/6 成功。室外至四楼 115.06 m、返回 114.85 m，点云最小机身余量均约 21.01 cm，事后仿真圆柱余量约 29.78 和 28.91 cm。此组缩小了碰撞检查的高度范围，未修改默认值。尚无真实机身底部、支撑和闭环行走验证。

## 复现

使用[原北线环境](README.md#复现)，在工作区根目录用新的名字录包和建图。已有数据不覆盖。

```bash
set -e
export ROS_DOMAIN_ID=171 NAVLAB_DOMAIN_ID=171 OPENBLAS_NUM_THREADS=1
name=building_full_north_inverted_ascent_noisy_repeat
work=data/north/inverted_repeat
python3 experiments/forward_lidar/record.py ascent "bags/$name" "$work" --inverted --height-m 0.70
python3 experiments/forward_lidar/verify.py ascent "bags/$name" "$work/result.json" --inverted --height-m 0.70
python3 experiments/forward_lidar/peaks.py "bags/$name"
./navlab.sh mapping --bag "$name" --frontend pointlio --stride 1
./navlab.sh maps export data/mapping/"$name"/*/frontend "$name"
./navlab.sh maps check "$name"
```

在 GPU 宿主机上复查本轮原始 v001 地图，要求有 v1 上楼图的栅格中心与请求文件。复查入口固定读正式地图名，重录的 repeat 版本需另行指定输入到脚本副本。

```bash
data/navigation/20261230_pct/venv/bin/python experiments/forward_lidar/plan.py \
  data/north/inverted_repeat_plan --sdf "$HOME/Datasets/Gazebo/models/legbot/BuildingFull/model.sdf"
```

本机 `data/north/inverted_ascent/` 中 compare.py 比较轨迹，plan/ 保存原端点结果。control.py 用于定位被拒边，validate.py 用 evaluate 重新执行完整机身检查，bottom17/ 和 bottom20/ 为诊断结果。CSV 中 plan 的 near 使用原竖装图请求，bottom17 和 bottom20 的 near 使用上述倒装图诊断目标。
