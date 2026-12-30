# 楼梯入口能提前多久发现

[报告索引](../../README.md) · [本组概览](../README.md)

**历史实验**　表中三组结果对应移除自研分类器前的版本。下方命令在当前版本只运行开源默认和适配两组。要复现完整三组对照，请使用 `ee3ba57` 源码。计分与制图仍可读取旧记录。

2026-12-28，NavLab 基线 `18729b9`，BuildingFull 04 上行回放 v1。[输入与摘要](input.json) · [逐组统计](summary.json) · [回放](../../../../experiments/stair_detection/replay.py) · [计分](../../../../experiments/stair_detection/summarize.py)

**已知建筑优先离线标出楼梯范围，行进时用点云复核入口、遮挡与障碍。** 仅靠最近 10 帧，适配过的开源方法在一楼确认过晚，二楼只有零散命中。三楼入口相对容易观察。未测试下楼、动态障碍、跨录包定位或实机控制。

![上楼接近过程的逐帧对比](timeline.png)

**读图方法**　0 秒是雷达原点越过首级前沿的时刻，−3 秒表示越线前三秒。右侧提前量从连续第三次命中算到越线，计算耗时另见表中 P95。图中“整图局部”表示每 0.1 秒按当前位置和航向从预建地图裁剪点云并重跑检测。[整图一次性提取](../automatic/README.md)没有这条时间轴。

## 数据与判据

- 使用 `bags/building_full_04`、`maps/building_full/v001`、同戳 Point-LIO 位姿，10 Hz。室外对照 [22,32) 秒，入口 [82,93)、[151,163)、[210,221) 秒。共 440 个时刻。三种输入、三套检测配置，每次共 3,960 次调用。第二轮各个输入使用独立检测器实例，全部输出序列与首次一致。保留两次原始记录于本机 `data/perception/20261228-stair-approach/run{1,2}/`。
- 输入为当前帧、含当前帧在内的最近 10 帧（跨度 0.9 秒）、已建地图按当前视角裁剪。先按同戳估计位姿变换，再转到当前雷达原点、航向朝 X、Z 向上的局部坐标系。单帧与十帧没有使用未来观测。整图来自同次录制，包含之后看见的点，有利于地图组，不能代表换路线重定位。整图裁剪后仍逐帧重算几何，单独的[整图预标注实验](../automatic/README.md)不受当前视角限制。
- 真值只用于评分。按仿真模型 Building.dae 首级边线记录载体原点向上楼方向越线的第一帧。三个入口分别为 88.3、157.8、216.4 秒，越线处 X 为 7.52、21.51、21.60 m，均在对应踏面宽度内。该时刻与足端接触时间不同。二楼从侧方接近，忽略逆向穿过边线延长线的时刻。
- 判定为目标楼梯需要同一候选中至少三个中心落入对应梯段的近似包围范围，沿梯段跨度至少 1.1 m。宽度外放 0.15 m，沿上行轴取相对首级 −0.4 至 9.8 m，相对参考斜面高度差小于 0.24 m。允许检测到中段，不能证明第一级边界已测准。只统计上行。连续 3 帧是本次对比约定，取首次达标的第三帧计算提前量，不保证此后持续命中。相邻十帧窗口共享九帧。
- 表中为越线前匹配帧数和首次连续确认提前量。未确认可能包含零散命中。P95 为本机检测调用时间，排除读包、位姿配准、拼窗、公共裁剪、打分和通信。提前量未扣除延迟及制动时间。

| 检测配置 | 输入 | 一至二楼 / 63 帧 | 二至三楼 / 68 帧 | 三至四楼 / 64 帧 | P95 ms |
| --- | --- | ---: | ---: | ---: | ---: |
| 开源默认 | 单帧、十帧、整图裁剪 | 均 0 | 均 0 | 均 0 | 5.11 / 34.29 / 13.83 |
| 开源适配 | 单帧 | 0 | 0 | 7，3.3 s | 3.56 |
| 开源适配 | 十帧 | 4，0.2 s | 4，未确认 | 28，3.6 s | 24.48 |
| 开源适配 | 整图裁剪 | 14，未确认 | 6，0.6 s | 14，1.7 s | 12.42 |
| NavLab | 单帧 | 0 | 0 | 0 | 7.08 |
| NavLab | 十帧 | 1，未确认 | 0 | 3，未确认 | 42.98 |
| NavLab | 整图裁剪 | 33，3.1 s | 28，2.5 s | 41，4.0 s | 28.78 |

开源适配十帧组在一楼连续确认时距首级边线仅 0.142 m，三楼为 2.130 m。两者是沿上行轴的投影。100 帧室外对照中各组均未报告上行楼梯，另有一次开源适配整图裁剪输出未匹配三至四楼目标。对照范围不足以估计通用误报率。

## 上游与参数

实际编译 [staircase_autonomy 独立检测核心](https://github.com/Prassi07/staircase_autonomy/tree/e403fbc6dc31a83c153a66d0c80457c5f5b25e1d/staircase_perception) 和直线提取代码，未修改源码。使用 [C++ 适配器](../../../../experiments/stair_detection/bridge.cpp)裁剪、PCL 2.5 cm 体素降采样、调用 StairDetector，仅取上行结果。未运行上游 ROS 通信、EKF、跨视角合并或行走控制。grid_map、elevation_mapping、traversability_estimation、elevation_mapping_cupy 未参与本次实验。

按上游 standalone YAML 设默认组。04 踏面间距约 0.873 m，超出默认 0.45 m 上限。适配组改安装高度 0.50 → 0.70 m、最小坡角 0.35 → 0.08 rad、最小级高 0.11 → 0.08 m、最大进深 0.45 → 1.15 m、X 上限 4 → 6 m、Z 范围 [−2.5, 1.5] → [−1.2, 0.7] m、直线提取最大距离 5 → 7 m。多个参数共同变化，不单独归因。两组均保留斜坡排除。NavLab 用相同适配裁剪范围、局部 5 cm 体素、水平面与低于当前雷达 10 cm 的标签，再调用现有地形分析。这里未用全局首次观测高度。两种方法的几何和预处理不同。

## 复现

在工作区外准备上游仓库并检出构建脚本指定的提交。在现有 Jazzy 容器的仓库根执行，使用 PCL 1.14、NumPy 1.26.4、OpenCV、ROS 2 MCAP 与原始仿真真值归档。构建脚本仅编译测试库。首轮和复测分别留档，新的输出路径不得已存在。

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/navlab_mapping:$PWD/experiments/ground_segmentation:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
r=experiments/stair_detection
work=$(mktemp -d)
git clone https://github.com/Prassi07/staircase_autonomy.git "$work/upstream"
git -C "$work/upstream" checkout --detach e403fbc6dc31a83c153a66d0c80457c5f5b25e1d
bash "$r/build.sh" "$work/upstream" "$work/build"
python3 "$r/replay.py" "$work/build/stair.so" "$work/replay"
python3 "$r/summarize.py" "$work/replay" > "$work/summary.json"
python3 -m unittest discover -s "$r" -p 'test*.py'
```

可在含 Pillow、NumPy 和 Noto Sans CJK 的宿主机运行 `python3 "$r/timeline.py" "$work/replay/measurements.json" "$work/timeline.png"`。没有加入正式构建、根菜单、地图导出或在线 ROS 接口。
