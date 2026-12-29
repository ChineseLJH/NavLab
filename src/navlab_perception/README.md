# navlab_perception

[模块接口总表](../../docs/module_io.md#离线地形分析) · [04 全图结果](../../docs/reports/terrain_04/automatic/README.md) · [地面分割对比](../../docs/reports/ground_segmentation/README.md)

当前提供 Python 离线入口。输入为完整地图及按原行排列的地面标签，输出为多层地形几何。没有在线 ROS 节点、菜单项或代价地图发布器。规划中的在线路径需要同戳、重力对齐的点云和运动估计。

## 地面分割接口

| 方法 | 数据来源与算法 | 适用范围 |
| --- | --- | --- |
| `view` | [局部水平面与观测高度](../../experiments/ground_segmentation/full_map.py)。按地图最小坐标划 12 × 12 × 2 cm 体素，当前高度层和相邻上下各一层内，5 × 5 水平邻域至少 13 个不同格有观测，且点低于首次入图时雷达位置超过 10 cm | 当前离线默认。需要完整地图、同版前端轨迹和帧索引。此近似方法由项目实现 |
| `pcl` | [PCL 约束 RANSAC](../../experiments/ground_segmentation/plane.cpp)。调平的单帧以雷达为原点，安装高度 0.70 m，取预计地面上下 0.45 m，法向偏离竖直不超过 15°，距离阈值 0.05 m，最多 100 次，优化系数 | 实时候选，当前用[离线回放](../../experiments/ground_segmentation/replay_04.py)按首次入图代表点映射标签。整图拟合一次的同名对照不接受为逐帧结果 |
| 其他 | [固定高度、Patchwork++、CSF](../../experiments/ground_segmentation/methods.py)和不加高度约束的局部水平面 | 保留作实验对照，不参与默认地形分析 |

[分割器](../../experiments/ground_segmentation/methods.py)输入为米制、有限、连续的 float32 XYZ 数组，形状 N × 3，输出为同序的 N 个 bool。无候选时全为 false。禁止删点、重排或以 false 表示障碍。RANSAC 适配器只输出内点掩码，未导出平面系数。

[地形读取器](navlab_perception/ground.py)读取地图 `run.json` 及其校验的 `map.pcd`、轨迹，还有分割目录的 `summary.json`、`masks.npz`。新归档用 `navlab.ground.v1`，含 `method`、`parameters`、`frame=map`，以方法名索引逐点标签和统计。检查地图版本、文件摘要、行数、掩码类型、候选数量和打包后 SHA-256。对未带 schema 的旧实验仍校验上述对应关系，并标记 legacy。缺失、方法或摘要不符则退出。

## 离线运行

在 Jazzy 开发容器的仓库根目录构建并加载安装环境。感知包通过 `ament_cmake_python` 安装，依赖 `navlab_mapping` 和 NumPy。实验用 PCL 适配器和第三方分割器保持独立。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/navlab_* --packages-up-to navlab_perception
source install/setup.bash
```

宿主机已有 Python 3.11+ 与 NumPy 时，也可直接从源码运行。此时用 `export PYTHONPATH="$PWD/src/navlab_mapping:$PWD/src/navlab_perception${PYTHONPATH:+:$PYTHONPATH}"` 代替上述环境准备。

已有地图和标签时运行以下命令。默认读 `view`，切换 `pcl` 时应指定回放目录并加 `--method pcl`。输出必须为新目录。写入失败可能留下不完整目录，缺少最后的 summary.json 时不要使用。

```bash
work=$(mktemp -d)
python3 -m navlab_perception.analyze maps/building_full/v001 \
    data/perception/20261228-ground/full-map "$work/terrain"
python3 -m unittest discover -s src/navlab_perception/test
```

若没有本机地面标签，可在上述环境中使用仓库中的同版索引从 04 地图重建。此步骤还需要 OpenCV，避免为离线分割重复回放原包。

```bash
work=$(mktemp -d)
python3 experiments/ground_segmentation/full_map.py "$work/ground" \
    --sources docs/reports/ground_segmentation/full_map/sources.npz
python3 -m navlab_perception.analyze maps/building_full/v001 "$work/ground" "$work/rebuilt"
```

## 地形算法与输出

[Settings 和算法](navlab_perception/terrain.py)统一记录默认值。[入口](navlab_perception/analyze.py)将参数、来源摘要、类别顺序、计时和楼梯候选写入 `navlab.terrain.v1` 的 summary.json。阈值是 04 的几何试验参数，尚未按具体机器人标定。

1. 按 map 系 XY 每 10 cm 分列，列内按 Z 排序，间隙超过 4.5 cm 时分层。同一 XY 允许多个高度，保留包括非地面在内的所有点的统计量。
2. 层内跨度超过 7.5 cm 时不拟合。取 3 × 3 邻域每列最接近的高度，最大匹配高差 30 cm。对高差在 6 cm 内、含中心至少 5 个且不共线的质心，用最小二乘拟合 z = ax + by + c。坡度取梯度模的反正切，粗糙度取竖直残差均方根。四邻最大绝对高差单独保存。
3. 将坡度至多 5°、粗糙度至多 1.5 cm 的相邻层按四连通聚合。每片至少 0.13 m²，90% 的高度偏离中位数不超过 4 cm。按升高方向连接候选片，要求高差 7.5～23 cm、中心水平距离 22～135 cm、横向重叠至少 40 cm、沿行进方向缺口至多 50 cm。
4. 至少连续三片，转角至多 35°，相邻级高之差至多 4 cm，间距小大比至少 0.55。每三个连续片至少两个片的平均地面标签比例达到 25%。优先保留较长的无重叠序列。仅标记观测到的片，不跨缺测补画完整台阶。

`terrain.npz` 的各数组按行对应一个高度层，按 ix、iy、z 排序。XY 网格以 map 原点为零，用向下取整索引，距离为米，角度为度。

| 数组 | 含义 |
| --- | --- |
| `ix, iy, x, y, z` | 水平格索引和实测质心坐标 |
| `count, span_m, ground_fraction` | 点数、垂直跨度、地面标签比例 |
| `support, slope_deg, roughness_m, jump_m` | 拟合支持数、坡度、粗糙度、相邻高差。证据不足的浮点特征为 NaN |
| `kind, stair_id` | 类别下标与本次结果中的楼梯编号，0 号表示无候选。编号不表示楼层 |

优先级从高到低为 stairs、edge、rough、slope、flat、unknown。已拟合的层出现至少 7.5 cm 高差时标 edge。rough、slope、flat 都要求当前层至少 25% 地面标签。缺测格始终未知。flat 只表示局部几何和标签条件满足，不能证明有足够净空、连续落脚面或安全通行能力。几何结果不清除障碍或楼梯禁行标记。
