# navlab_perception

[模块接口总表](../../docs/module_io.md#地面分割离线实验) · [地面分割对比](../../docs/reports/ground_segmentation/README.md)

本包只提供离线地面标签读取和校验。标签由[独立实验](../../experiments/ground_segmentation/)生成，表示地面候选。不能据此判断机器人能否通过。当前没有在线 ROS 节点或代价地图发布器。

## 地面分割接口

| 方法 | 数据来源与算法 | 适用范围 |
| --- | --- | --- |
| `view` | [局部水平面与观测高度](../../experiments/ground_segmentation/full_map.py)。按地图最小坐标划 12 × 12 × 2 cm 体素，当前高度层和相邻上下各一层内，5 × 5 水平邻域至少 13 个不同格有观测，且点低于首次入图时雷达位置超过 10 cm | 需要完整地图、同版前端轨迹和帧索引。此近似方法由项目实现 |
| `pcl` | [PCL 约束 RANSAC](../../experiments/ground_segmentation/plane.cpp)。调平的单帧以雷达为原点，安装高度 0.70 m，取预计地面上下 0.45 m，法向偏离竖直不超过 15°，距离阈值 0.05 m，最多 100 次，优化系数 | 实时候选，当前用[离线回放](../../experiments/ground_segmentation/replay_04.py)按首次入图代表点映射标签。整图拟合一次的同名对照不接受为逐帧结果 |
| 其他 | [固定高度、Patchwork++、CSF](../../experiments/ground_segmentation/methods.py)和不加高度约束的局部水平面 | 保留作实验对照 |

[分割器](../../experiments/ground_segmentation/methods.py)输入为米制、有限、连续的 float32 XYZ 数组，形状 N × 3，输出为同序的 N 个 bool。无候选时全为 false。禁止删点、重排或以 false 表示障碍。RANSAC 适配器只输出内点掩码，未导出平面系数。

[地面标签读取器](navlab_perception/ground.py)读取地图 `run.json` 及其校验的 `map.pcd`、轨迹，还有分割目录的 `summary.json`、`masks.npz`。新归档用 `navlab.ground.v1`，含 `method`、`parameters`、`frame=map`，以方法名索引逐点标签和统计。检查地图版本、文件摘要、行数、掩码类型、候选数量和打包后 SHA-256。对未带 schema 的旧实验仍校验上述对应关系，并标记 legacy。缺失、方法或摘要不符则退出。

## 读取地面标签

在仓库根目录使用已安装的包，或将 `src/navlab_mapping` 和 `src/navlab_perception` 加入 `PYTHONPATH`。以下示例需要已有的 [04 整图分割归档](../../docs/reports/ground_segmentation/full_map/README.md)，读取时不修改地图和标签。

```python
from pathlib import Path
from navlab_perception.ground import load_ground

points, mask, source = load_ground(
    Path("maps/building_full/v001"),
    Path("data/perception/20261228-ground/full-map"),
    "view",
)
```

返回完整地图 XYZ（map 系，米）、同序布尔掩码和来源摘要。读取逐帧 PCL 归档时同时更换目录和方法。文件缺失或校验失败时抛出异常。
