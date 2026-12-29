# 完整 PCD 地面分割 · BuildingFull 04

[报告索引](../../README.md) · [本组概览](../README.md)

2026-12-28，NavLab 基线 `18729b9`。[第一轮](../README.md)用 03 的单帧扫描与 04 的室外裁剪分别测试。本轮处理 Point-LIO 的 `maps/building_full/v001/map.pcd` 全部 2,509,225 点，包含室外、楼层和楼梯。[实测结果与摘要](summary.json) · [分割实现](../../../../experiments/ground_segmentation/full_map.py)

![三种方法在两处楼梯的垂直截面](sections.png)

## 输入及判断

- 固定高度、PCL 单平面和 CSF 沿用第一轮室外组参数，取消 x < 26 m 裁剪。PCL 仍只在预计地面上下 0.45 m 范围内拟合一次。上述配置面向单个地表。Patchwork++ 在第一轮按雷达单帧测试，本轮没有将累计地图当成单次扫描。
- **局部水平面**只使用 PCD 中的 XYZ。以点云最小坐标为原点划分 12 × 12 × 2 cm 体素。对每个点查看其高度格及上下各一格，在 5 × 5 水平邻域中至少 13 个不同 XY 格有回波才保留。该方法允许同一 XY 有多处候选，也会选中天花板。
- **加观测高度**在上述结果中保留比该点首次入图时的雷达位置低超过 10 cm 的点。高度来自同版 Point-LIO 轨迹和[帧索引](sources.npz)，没有给分割器楼层高度、楼梯位置或仿真真值。两种局部方法均为本次实验实现，阈值参考本场景的试验结果，尚无独立测试场景。部分高于雷达的上行台阶可能被排除。低于雷达的水平物体仍可能被误选。
- PCD 没有逐点时间戳。[索引生成脚本](../../../../experiments/ground_segmentation/map_reference.py)从原始 04 录包只读回放，复用建图记录器的首次体素入图顺序，逐帧验证坐标误差不超过 0.00001 m。共 2,752 帧，索引仅保存每帧结束行号（不含该行）及地图、轨迹摘要。换图或重排后需要重建。分割用的是已有完整地图，原包只在重建索引及评分参考时需要。

## 结果与限制

| 方案 | 候选点 | 二楼地面 | 三楼地面 | 四楼地面 | 踏面参考点 | 头顶点误选 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 固定高度 | 871,198 | 0 | 0 | 0 | 0 | 0 |
| PCL RANSAC | 856,088 | 0 | 0 | 0 | 0 | 0 |
| CSF | 890,148 | 20,272 | 0 | 0 | 242 | 0 |
| 局部水平面 | 1,987,276 | 52,011 | 31,810 | 57,107 | 2,934 | 177,685 |
| 加观测高度 | 1,204,641 | 52,011 | 31,810 | 57,107 | 2,934 | 0 |
| 参考点总数 | — | 52,064 | 32,149 | 57,147 | 2,952 | 184,724 |

独立评分时，把入图点从估计位姿逆变回机体系，再用同戳仿真真值转换到 world，沿用[第一轮几何区域](../README.md#参考区域与参数)。每个入图点只计一次。加观测高度后，室外地面选中 523,778 / 525,315，室外离地点误选 18 / 154,574。头顶参考本身由高于传感器 0.25 m 的条件选出，因此观测高度过滤与此指标相关，不能用零误选证明所有天花板都已去除。

**楼梯只测到了部分踏面。** 按各段参考高度起点 0.095、1.595、3.070 m 与每级 0.13636 m 高差，将区域内 world 高度折算为最接近的踏面序号，得到下表。零样本可能来自遮挡、采样角度、首次体素入图或参考范围限制，不能视为算法成功或失败。

| 楼梯 | 有参考点的踏面区域 / 预设区域 | 命中点 / 参考点 |
| --- | ---: | ---: |
| 一至二楼 | 6 / 10 | 1,155 / 1,155 |
| 二至三楼 | 6 / 11 | 931 / 946 |
| 三至四楼 | 5 / 10 | 848 / 851 |

本轮不判断可通行性。剖面中能看到缺口，未选中的部分保持原样交给后续分析。两份导出 PCD 分别有 1,204,641 和 1,304,584 点，按掩码合并后逐点 XYZ 与输入按位相同。本机结果在 `data/perception/20261228-ground/full-map/`。未修改正式地图、导航栅格和 ROS 节点。

## 从原地图复现

在仓库根使用 NumPy 和 OpenCV。提供已核验的索引即可直接分割，无需重放。输出必须为新目录。省略 `--sources` 时输出仅按局部水平面筛选的对照组，其中包含天花板。

```bash
export PYTHONPATH="$PWD/src/navlab_mapping"
bench=experiments/ground_segmentation
report=docs/reports/ground_segmentation/full_map
work=$(mktemp -d)
python3 "$bench/full_map.py" "$work/results" --sources "$report/sources.npz"
python3 -m unittest discover -s "$bench" -p 'test*.py'
```

需要完整对比和评分时，进入第一轮的 Jazzy 容器，按[依赖和编译说明](../README.md#复现)准备 `$work/deps`、`$work/plane.so` 与 PYTHONPATH。容器实测 NumPy 1.26.4、OpenCV 4.6.0，宿主机 NumPy 2.3.5、OpenCV 4.10.0 独立分割的两个 PCD 与容器输出逐字节一致。汇总中的 ms 是单次方法调用时间，排除回放、索引读取、评分与导出。

```bash
source /opt/ros/jazzy/setup.bash
python3 "$bench/map_reference.py" "$work/score04.npz"
python3 "$bench/full_map.py" "$work/compare" --sources "$work/sources.npz" \
    --library "$work/plane.so" --reference "$work/score04.npz"
```

[剖面图脚本](../../../../experiments/ground_segmentation/sections.py)在宿主机对完整对比目录运行，需要 Pillow 和 Noto Sans CJK。命令为 `python3 "$bench/sections.py" "$work/compare"`，上下图分别取 map 系 x = 47.65 和 33.70 m 左右 0.73 m 范围。
