# 北线雷达前倾 30° 和 45° 实测

[录包参数](README.md#北线录包与参数) · 北线上楼，30°、45°、90°、180°，0.70 m，带噪声 IMU。[自动录制](../../recording.md)用 `./navlab.sh record-preset north_tilt30 north_tilt45 north_forward_up north_inverted_70`。

2026-12-30 · v6 · NavLab `ee3ba57` 加[本轮实验脚本](../../../experiments/forward_lidar/) · BuildingFull · ROS 2 Jazzy

[北线采集](README.md) · [四组轨迹](tilt_metrics.csv) · [逐请求规划](tilt_paths.csv) · [三楼转角点云来源](tilt_landing.csv)

**两种斜装都改善了楼梯横向定位。三楼转角仍有约 19 cm 的虚假高差，阻断了通往四楼的路径。** 如果要选一个角度继续排查，可先用 30°。它在这次采集中最大位置误差稍小，定位精度与 45° 接近。每个角度只跑一次，暂时无法判断哪种安装更稳定。

## 同路线 Point-LIO 结果

北线上楼 43 个航点，全程约 164.3 m。各自首个同戳真值位姿对齐，比较所有入图帧。起步后从真值离开起点 1 mm 算起。前端体素 30 cm，地图体素 5 cm，归档间隔 1，未做后端校正。沿用[二至三楼窗口](body.md)，楼梯横向为建筑系 X。各组初始静止时长、噪声样本不同。南线 04 路线不同，未列入横向比较。

| 指标，单位 cm | 30° 前倾 | 45° 前倾 | 90° 竖装 | 180° 倒装 |
| --- | ---: | ---: | ---: | ---: |
| 全程位置 RMSE | 11.71 | 11.77 | 46.32 | 11.59 |
| 起步后位置 RMSE | 11.80 | 11.85 | 49.56 | 11.67 |
| 最大位置误差 | 24.36 | 26.49 | 84.94 | 24.38 |
| 终点位置误差 | 12.01 | 13.07 | 22.44 | 15.17 |
| 全程高度 RMSE | 10.28 | 10.37 | 6.73 | 9.58 |
| 二至三楼横向 RMSE | 3.49 | 3.36 | 61.02 | 5.70 |
| 三至四楼横向 RMSE | 2.75 | 3.56 | 58.69 | 7.24 |
| 二楼直廊 1 s 的 X 位移误差 | +0.24 | −0.30 | +39.71 | +0.43 |

直廊从世界坐标约 (11.287, −4.437, 2.159) m 开始，真值沿 X 移动约 1.200 m。30° 在 68.5～69.5 s 估计 1.2023 m，45° 在 70.3～71.3 s 估计 1.1969 m。两趟斜装的主要误差在高度方向。

## 双向规划与失败定位

每个安装角只读本次上楼图，交换端点离线规划。使用[原机身硬约束](body.md)，半径 30 cm 加侧向余量 20 cm，检查离地 17～70 cm。PCT 水平分辨率 10 cm、切片间隔 50 cm、允许步高 17 cm、代价阈值 20，保留原膨胀、未知区保护和线段复核。端点为 04 初始雷达系地面坐标，高度容差 10 cm。未修改默认导航参数，未做下楼采集或闭环行走。

| 原固定请求 | 30° | 45° |
| --- | --- | --- |
| 室外至任一楼层、四楼回室外 | 室外格无地面 | 室外格无地面 |
| 一楼至二楼 / 反向 | 13.74 / 13.73 m | 13.75 / 13.75 m |
| 二楼至三楼 / 反向 | 38.93 / 38.91 m | 38.37 / 38.36 m |
| 三楼至四楼 / 反向 | 双向搜索无路 | 双向搜索无路 |
| 成功的四条路径中最小机身余量 | 22.80 cm | 22.98 cm |

**室外起点。** 原请求 (0.05, 0.05, −0.67) m 和旧竖装图的 near 起点在两张斜装栅格中都没有地面。仅在独立诊断中为无效端点选取水平距离不超过 1.5 m、高差小于 0.35 m 的可用格，按水平距离加 0.1 倍绝对高差选最小值，保留全部室内目标。30° 起点移 1.37 m 到 (0.342, 1.385, −0.697) m，45° 移 0.98 m 到 (0.342, 0.985, −0.698) m。此时都能从室外到一、二、三楼，到三楼分别为 86.29 和 86.07 m，圆柱净余量均约 26.46 cm。原起点到诊断起点这段未验证。单独将检查下界提高到 20 cm 仍无法到四楼。

**三楼转角。** 两图从三楼原目标到走廊 (45.04, −10.52, 2.15) m 都通过。从楼梯口 (47.64, −10.22, 2.16) m 到四楼原目标也都通过。中间的转角两图都无路。额外用原始 PCT 栅格单独搜索三楼到四楼也无路，失败发生在 A* 搜索阶段。

[回查脚本](../../../experiments/forward_lidar/landing.py)在 X 为 45.7～46.9、Y 为 −13.5～−12.5、Z 为 1.87～2.33 m 的窗口内，用存图前相同的变换和 float32 XYZ 逐字节匹配归档，找回全部 2,135 个保留点的首次观测。再用同戳真值位姿重投影，按传感器在点上方或下方分组。下表高度均为中位数，坐标原点与规划一致。

| 安装 | 观测方向 | 点数 | 包内时间 s | 建图 Z m | 真值重投影 Z m |
| --- | --- | ---: | ---: | ---: | ---: |
| 30° | 二楼向上 | 320 | 120.0～121.9 | 2.189 | 2.175 |
| 30° | 三楼向下 | 565 | 135.9～151.7 | 2.006 | 2.240 |
| 45° | 二楼向上 | 286 | 121.8～123.0 | 2.193 | 2.175 |
| 45° | 三楼向下 | 964 | 137.8～154.5 | 1.994 | 2.242 |

真值重投影中楼板上表面高约 6.5～6.8 cm。Point-LIO 把三楼向下的回波压低了约 23～25 cm，导致两面顺序颠倒。PCT 取切片下方最高点，有底面回波的格子会选到偏高的底面，旁边只有上表面回波的格子则选到偏低的地面。例如 Y 为 −12.915 m 的第 2 层切片（从 0 编号），30° 在 X 从 46.142 到 46.242 m 时地面从 2.008 跳至 2.193 m，45° 在 X 从 46.242 到 46.342 m 时从 2.002 跳至 2.197 m。两处分别跳了 18.6 和 19.5 cm，超过 17 cm，邻格代价均为 50。此处需要优先检查跨层高度漂移和楼板两面混入的问题。现有结果尚未验证后端能否修复该处。

## 采集与核查

| 项目 | [30°](tilt30deg.json) | [45°](tilt45deg.json) |
| --- | ---: | ---: |
| 点云帧 / 同戳真值和 IMU 配对 | 2,103 / 2,103 | 2,100 / 2,100 |
| 200 Hz noisy IMU 条数 | 42,070 | 41,996 |
| 静止加速度各轴标准差 m/s² | 0.00991～0.01013 | 0.00970～0.00986 |
| 静止角速度各轴标准差 rad/s | 0.000766～0.000783 | 0.000741～0.000797 |
| 去重力加速度峰值 m/s² | 0.642 | 0.637 |
| 有限 XYZ 占比 | 79.55% | 81.63% |
| 一至二 / 二至三 / 三至四楼踏面命中格数 | 799 / 880 / 800 | 800 / 880 / 800 |
| 入图帧 / 地图点数 | 2,102 / 2,201,784 | 2,099 / 2,210,992 |

时钟、点云、IMU、真值时序均未见缺样。每趟首帧用于初始化。[踏面采样区](README.md#踏面覆盖)分别有 800、880、800 个 10 cm 格，按多帧真值投影统计。满覆盖也可能遇到转角断路。

雷达和外壳绕载体 +Y 旋转，扫描原点不变。原生仰角复核为 −7°～+52°，正前方竖直截面理论范围分别为 −37°～+22° 和 −52°～+7°，其他方位会变化。写包前已将点云转到载体系，仿真 IMU 固定在载体上。实机内置 IMU 会随雷达转动，需要按真实外参处理。Gazebo 无回波的无穷值在线性组合时触发过无效运算警告。复核 4,201 个入图帧的归档 XYZ 全部有限。后续脚本仅局部屏蔽该警告，保留无效点供原过滤流程剔除。

## 数据与复现

包目录为 `bags/<name>/`，地图为 `maps/<name>/v001/`。前端归档在 `data/mapping/<name>/<run>/frontend/`。

| name | run | 采集与诊断目录 |
| --- | --- | --- |
| `building_full_north_tilt30deg_ascent_noisy` | `20261230_102223_000463` | `data/north/tilt30deg_ascent/` |
| `building_full_north_tilt45deg_ascent_noisy` | `20261230_102218_334557` | `data/north/tilt45deg_ascent/` |

在[原北线容器环境](README.md#复现)中重录使用新名称。两趟可依次运行。

```bash
set -e
export OPENBLAS_NUM_THREADS=1
for d in 30 45; do
  name="building_full_north_tilt${d}deg_ascent_noisy_repeat"
  work="data/north/tilt${d}deg_repeat"
  python3 experiments/forward_lidar/record.py ascent "bags/$name" "$work" --pitch-deg "$d" --height-m 0.70
  python3 experiments/forward_lidar/verify.py ascent "bags/$name" "$work/result.json" --pitch-deg "$d" --height-m 0.70
  python3 experiments/forward_lidar/peaks.py "bags/$name"
  ./navlab.sh mapping --bag "$name" --frontend pointlio --stride 1
  ./navlab.sh maps export data/mapping/"$name"/*/frontend "$name"
  ./navlab.sh maps check "$name"
done
```

在 GPU 宿主机用[既有 PCT 环境](../traversability_04/README.md#复现)复测本次原名 v001 地图。需要北线 v1 的栅格中心与请求，以及另两种安装的历史地图和源归档。以下命令使用独立输出目录，未自动切换到重录版本。

```bash
set -e
py=data/navigation/20261230_pct/venv/bin/python
sdf="$HOME/Datasets/Gazebo/models/legbot/BuildingFull/model.sdf"
out=data/north/tilt_repeat
mkdir "$out"
"$py" experiments/forward_lidar/compare.py "$out/metrics.csv"
for d in 30 45; do
  "$py" experiments/forward_lidar/plan.py "$out/$d/plan" --pitch-deg "$d" --sdf "$sdf"
  "$py" experiments/forward_lidar/diagnose.py "$out/$d/plan" "$out/$d" --sdf "$sdf"
done
"$py" experiments/forward_lidar/landing.py "$out/landing.csv" "$out/30/plan" "$out/45/plan"
```

路径表中 0 代表室外，1～4 代表楼层。plan 的 fixed 是原目标，near 沿用竖装图请求。bottom17 和 bottom20 的 fixed 仍是原目标，near 只更换室外点。每组 results.json 含端点、输入摘要和碰撞参数。只有通过检查的路径才保存 XYZ。
