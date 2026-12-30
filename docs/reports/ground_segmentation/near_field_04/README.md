# 04 原始扫描的近场覆盖

[报告索引](../../README.md) · [本组概览](../README.md)

2026-12-28，基线 `18729b9`，实验 v1。沿用 [04 回放](../replay_04/README.md)的 2,752 帧、同戳 Point-LIO 姿态与 PCL 1.14 单平面配置，统计全部 184,316,020 次观测。逐帧先分割，再用同戳仿真位姿在 world 系计算水平距离和[几何参考区域](../README.md#参考区域与参数)。包括重复观测，未筛选首次入图点。[统计脚本](../../../../experiments/ground_segmentation/near_field_04.py) · [结果与摘要](summary.json)

| 参考区域 | 0 至不足 2 m 的点数 | 2 至不足 5 m 的点数 | 最近距离 m |
| --- | ---: | ---: | ---: |
| 室外地面 | 0 | 0 | 5.46 |
| 二至四楼地面合计 | 0 | 3,886 | 3.21 |
| 三段踏面合计 | 0 | 16,158 | 2.44 |

0 至不足 2 m 内有其他物体回波，以上参考区域没有样本，无法计算此范围内的地面识别率。[旧 04](../../forward_lidar/README.md#南线历史录包) 的仿真[雷达原生视场](../../../../src/navlab_simulation/models/lidar_platform/model.sdf)最低仰角约 −7°，当时水平安装（当前默认倒装）、离地 0.70 m 时理想平地的最近水平交点约为 5.70 m。姿态、高差和参考容差会影响实际数值。单帧缺回波不能视为可通行。

按[实验准备步骤](../README.md#复现)在 Jazzy 开发容器编译 plane.so，仓库根执行。输出路径须未使用。

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH="src/navlab_mapping:$PYTHONPATH" python3 experiments/ground_segmentation/near_field_04.py "$work/plane.so" "$work/near_field_04.json"
```
