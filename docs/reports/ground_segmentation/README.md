# 地面分割第一轮对比

[报告索引](../README.md) · [南线水平 0.70 m · 03、04 录包对照](../forward_lidar/README.md#南线历史录包)

2026-12-28，NavLab 基线 `18729b9`。只测候选地面掩码，不改定位地图、导航栅格或规划器。[实现](../../../experiments/ground_segmentation/) · [复测原始数值与输入摘要](summary.json) · [模块接口](../../module_io.md#地面分割离线实验)

后续[完整 PCD 分割实验](full_map/README.md)取消室外裁剪，增加楼板和楼梯剖面复核。[04 逐帧分割](replay_04/README.md)在同一批扫描上对比 PCL RANSAC、Patchwork++ 和 CSF。

[近场覆盖复核](near_field_04/README.md)检查原始扫描的距离分布。[地形剖面对照](../terrain_04/README.md)检查排除地面点对台阶测量的影响。

## 两次录包与两类输入

`building_full_03` 和 `building_full_04` 是 Gazebo 同一场景、起点和路线的两次录制，原始点云分别有 2,746 帧和 2,753 帧。都能提取扫描，也都能建图。复用已有产物可以避免重新回放。两者不代表不同场景，以下两组只能在组内横比。

- 单帧组用 03 的 Point-LIO 前端归档。2,745 个有效位姿每 10 帧保存一次点云，共 275 帧、18,414,434 个点。只用前端同戳姿态把机体系扫描旋转至 odom 轴向，原点留在传感器。假设离地 0.70 m。真值只在分割之后用于划出评估区域。
- 整图组用 04 的 Point-LIO 三维地图 `building_full/v001`，只取 map 系 x < 26 m 的室外部分，共 740,846 点。沿用 [C4](../navigation_04/README.md) 参考面 z = −0.67 m，不做多层投影。
- 机器为 Intel Core Ultra 9 185H，ROS 2 Jazzy 镜像，PCL 1.14.0，NumPy 1.26.4。记录从输入数组到布尔掩码的墙钟耗时，包含适配和结果转换，排除读盘、调平、打分及库加载。逐帧计时包含首次调用。两次运行的 825 个单帧掩码和 3 个整图掩码的摘要全部一致。首测与追加前向统计的复测分别保存在本机 `data/perception/20261228-ground/run1` 和 `run2`，每次均含逐帧 CSV 和汇总 JSON。

## 单帧组

表中比例是指定参考区域内点被选为候选地面的比例，按点汇总。室外离地点和头顶点两列越低越好。其余比例只度量参考点覆盖，不能当成全图准确率。

| 方法 | 室外地面 | 二楼 / 三楼 / 四楼地面 | 楼梯踏面 | 室外离地点 | 室内头顶点 | P50 / P95，ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 相对高度 ±9 cm | 99.99% | 99.97% / 99.38% / 98.67% | 0% | 0.019% | 0% | 0.10 / 0.26 |
| PCL RANSAC | 100.00%¹ | 53.76% / 98.56% / 99.95% | 18.06% | 0% | 0% | 1.87 / 4.98 |
| Patchwork++ | 82.17% | 80.17% / 96.67% / 85.90% | 74.46% | 2.291% | 0.012% | 7.29 / 8.48 |

¹ 室外地面 PCL 选中 336,144 / 336,154，四舍五入后为 100.00%。高度法有三帧未选中任何点，另两种方法均为零帧。

| 踏面参考区域 | 参考点 / 有效帧 | 相对高度 | PCL | Patchwork++ |
| --- | ---: | ---: | ---: | ---: |
| 一至二楼 | 1,495 / 9 | 0 | 0 | 804 |
| 二至三楼 | 651 / 7 | 0 | 120 | 617 |
| 三至四楼 | 916 / 8 | 0 | 433 | 859 |
| 以上三段中机体前方的子集 | 1,347 / 11 | 0 | 553 | 1,310 |

**前方 2 m 内没有符合筛选条件的踏面参考点。** 前方指原始机体系 x > 0，近处另要求水平距离 ≤ 2 m。分母为零时记录 null。不能由这组数据推出近距离可见性、楼梯检测成功率或能否上楼。下一步优先用更密集的上楼片段复核近处观测，再检查 Patchwork++ 的室外误选。保留原始点供后续地形分析。

### 参考区域与参数

[评估代码](../../../experiments/ground_segmentation/run.py)用同戳仿真位姿投到 world，按场景几何给部分点设置参考标签。位置单位均为米。只在传感器高度接近各层采集高度时统计相应平地。室外取 x < 0、|z| ≤ 0.03 的地面和 z ≥ 0.12 的离地点。室内取 9.5 < x < 19.9、|y| < 5，参考高度分别为 1.46、2.983、4.433，容差 0.03。高于传感器 0.25 以上的点单独统计。

踏面参考取自本地 `legbot/Building.dae` 的水平表面几何，模型 SHA-256 为 `40656559c56f37320789c779e59f7db4d4d3d7fcb4387cbaff3010d2cbe9fdc0`。按三段楼梯分别划定截面，间隔约 0.873，高差约 0.13636。取中心区域内高度误差小于 0.025 且低于传感器 0.1 以上的点。排除边缘和下表面，不覆盖所有台阶。该几何近似会受模型、采样和测距误差影响。重复观测也会重复计数。

- [PCL 约束平面](https://pointclouds.org/documentation/classpcl_1_1_sample_consensus_model_perpendicular_plane.html)先取预计地面上下 0.45 m 范围，法向相对竖直方向容许 15°，距离阈值 0.05 m，最多 100 次，优化系数。只拟合一个平面。
- [Patchwork++](https://github.com/url-kaist/patchwork-plusplus) 按时间顺序复用估计器，安装高度 0.70 m，范围 0.1～40 m，XYZ 归档无强度，关闭 RNR。其余保持 1.4.1 默认。抽帧频率约 1 Hz，未验证 10 Hz 在线运行。

## 室外整图组

[CSF](https://github.com/jianboqi/CSF) 使用 0.20 m 布料分辨率、0.09 m 分类阈值、刚度 3、最多 500 次迭代、步长 0.65，关闭斜坡后处理。与另两种方法共享同一裁剪。以下为单次运行，新增和减少都相对高度法。没有逐点真值，差异数不能直接判定优劣。

| 方法 | 候选地面点 | 新增 | 减少 | 耗时 ms |
| --- | ---: | ---: | ---: | ---: |
| 高度法 | 567,709 | 0 | 0 | 1.67 |
| PCL RANSAC | 555,127 | 65 | 12,647 | 53.06 |
| CSF | 565,105 | 1,097 | 3,701 | 130.21 |

## 复现

在 NavLab 开发容器、仓库根目录执行。依赖锁定为 Linux x86_64 CPython 3.12 轮子，仅安装到临时目录。离线时在 pip 命令中加 `--no-index --find-links <本地轮子目录>`。保存报告时将输出指向新的持久目录。

```bash
set -e
bench=experiments/ground_segmentation
work=$(mktemp -d)
python3 -m pip install --no-deps --only-binary=:all: --require-hashes --target "$work/deps" -r "$bench/requirements.txt"
export PYTHONPATH="$work/deps:$PWD/src/navlab_mapping" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
g++ -std=c++17 -O2 -fPIC -shared "$bench/plane.cpp" -o "$work/plane.so" $(pkg-config --cflags --libs pcl_segmentation)
python3 -m unittest discover -s "$bench" -p test_ground.py
python3 "$bench/run.py" data/mapping/building_full_03/20261227_083143_812205/frontend "$work/plane.so" "$work/results"
cat "$work/results/summary.json"
```
