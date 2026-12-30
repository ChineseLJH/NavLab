# 04 多层地形分析

[报告索引](../../README.md) · [本组概览](../README.md)

**历史实验**　当前版本已移除自研地形分类。复现以下计算需使用移除前的 `ee3ba57` 源码和对应数据。已有归档仍可单独评分。

2026-12-28，NavLab 基线 `18729b9`，离线地形 v1。[算法和字段](https://github.com/ChineseLJH/NavLab/blob/ee3ba57e49c7de5edfeb93c7b1a681737bdec42d/src/navlab_perception/README.md) · [完整地图实验](view.json) · [逐帧标签对照](pcl.json) · [参考点统计](scores.json)

## 从全图寻找台阶

输入为 `maps/building_full/v001` 的 Point-LIO 完整地图，共 2,509,225 点。使用局部水平面加观测高度的标签。全图搜索不输入楼梯坐标、数量、场景模型、仿真真值或路线。沿用[首测](../README.md)已知场景，阈值参考了 04 的实际情况，尚无独立场景验证。下图的剖面位置只用于复核。

![地图侧视剖面](stairs.png)

| 匹配位置 | 候选编号 | 连续水平片 | 级高中位数 | 片中心水平间距中位数 | 踏面参考点命中 | 仍为 flat |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 一至二楼 | 2 | 6 | 13.45 cm | 91.25 cm | 1,137 / 1,155 | 0 |
| 二至三楼 | 1 | 6 | 13.32 cm | 89.54 cm | 922 / 946 | 0 |
| 三至四楼 | 3 | 3 | 13.20 cm | 80.77 cm | 374 / 851 | 27 |

片中心间距会受遮挡、局部缺失和片形状影响，不能直接作为踏面深度。共找到三条局部序列，未恢复完整楼梯边界。三至四楼仅覆盖 43.95% 的踏面参考点。其余 477 个点中，238 个为 slope、97 个为 rough、53 个为 edge、62 个为 unknown、27 个为 flat。

### 地面标签的影响

两次均以相同几何参数处理完整地图。共生成 414,424 个高度层记录。主机 NumPy 2.3.5，计时仅含地形计算，不含分割、读取、校验、写入或评分。

| 标签来源 | 耗时 | 全图候选段 | 踏面参考命中 | 踏面误标 flat |
| --- | ---: | ---: | ---: | ---: |
| 整图局部水平面加观测高度 | 1.16 s | 3 | 2,433 / 2,952 | 27 |
| 逐帧 PCL RANSAC 首次入图标签 | 1.08 s | 1 | 374 / 2,952 | 232 |

算法要求连续片中有地面标签支持。RANSAC 在前两段上支持不足，漏掉两条候选。该对照只检验标签与当前地形规则的组合，无法评价实时多帧融合。后续应验证上表面与背面的区分，以及多次观测如何提供支撑证据。

[复核脚本](../../../../experiments/terrain/review.py)将各层类别还原到输入点，只在分析完成后读取[仿真几何参考](../../ground_segmentation/full_map/README.md)。预设的 31 个踏面区域仅 17 个有参考点。室外地面及二到四楼地面参考点中未见 stairs。整图方案仍有 4,326 个头顶参考点被标为 flat，不可将平面直接转成可走区域。本结果没有接入 Nav2、在线避障或运动控制。

## 复现

先按[离线入口](https://github.com/ChineseLJH/NavLab/blob/ee3ba57e49c7de5edfeb93c7b1a681737bdec42d/src/navlab_perception/README.md#离线运行)设置环境，使用全新工作目录。本机原始结果位于 `data/perception/20261228-terrain-v1/`。完整地图标签可从已验证帧索引重建，本次重建的 view 掩码 SHA-256 与历史结果一致。对照需要[逐帧回放归档](../../ground_segmentation/replay_04/README.md)。独立评分和绘图另需参考掩码、Pillow 与 Noto Sans CJK。

```bash
base=data/perception/20261228-ground
out=$(mktemp -d)
python3 -m navlab_perception.analyze maps/building_full/v001 "$base/full-map" "$out/view"
python3 -m navlab_perception.analyze maps/building_full/v001 "$base/replay04" "$out/pcl" --method pcl
python3 experiments/terrain/review.py "$out" "$base/full-map/score04.npz" "$out/review"
```

主实验由 NumPy 实现，参考 [traversability_estimation](https://github.com/leggedrobotics/traversability_estimation) 的坡度、粗糙度与台阶指标。后续滚动局部高程图可评估 [grid_map](https://github.com/ANYbotics/grid_map) 的栅格属性管理。当前全图同一 XY 需保留数量不固定的多个实体表面，采用稀疏高度层存储。两个上游项目均未安装或参与本次运算。
