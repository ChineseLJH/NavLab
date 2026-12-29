# 独立实验

[文档首页](../docs/README.md) · [报告索引](../docs/reports/README.md)

在仓库根目录执行下列脚本。每组报告都列出了实际输入、依赖版本、复现命令和测量范围。实验脚本与测试留在这里，可复用的工程实现由 [src](../src/) 下的模块提供。正式模块的输入输出见[接口总表](../docs/module_io.md)。

| 实验 | 入口与输入 | 结果与复现 |
| --- | --- | --- |
| [地面分割](ground_segmentation/) | [单帧](ground_segmentation/run.py)读取 03 归档，[整图](ground_segmentation/full_map.py)读取 04 Point-LIO 地图，[回放](ground_segmentation/replay_04.py)和[近场检查](ground_segmentation/near_field_04.py)读取 04 录包 | [候选方法](../docs/reports/ground_segmentation/README.md) · [整图分割](../docs/reports/ground_segmentation/full_map/README.md) · [逐帧对照](../docs/reports/ground_segmentation/replay_04/README.md) · [近场覆盖](../docs/reports/ground_segmentation/near_field_04/README.md) |
| [地形复核](terrain/) | [剖面](terrain/profile.py)读取 04 地图与两组地面标签，[评分](terrain/review.py)读取 [navlab_perception](../src/navlab_perception/README.md) 的离线结果和参考掩码 | [手选剖面](../docs/reports/terrain_04/README.md) · [全图搜索](../docs/reports/terrain_04/automatic/README.md) |
| [楼梯检测](stair_detection/) | [回放](stair_detection/replay.py)比较同一段 04 轨迹的单帧、近期十帧和已建地图裁剪，[计分](stair_detection/summarize.py)统计连续确认提前量 | [入口检测对照](../docs/reports/terrain_04/approach/README.md) |
| [单层导航](navigation/) | [投影](navigation/grid.py)读取 04 地图，[静态规划](navigation/run.py)调用 Nav2，可选读入 03 定位结果 | [路径和拱门验证](../docs/reports/navigation_04/README.md) |

## 运行与归档

- 从仓库根运行 `./navlab.sh test` 构建工程并检查实验单元测试。完整数据回放、独立开源检测器编译和 Nav2 路径验证按上表对应报告执行。
- ROS 2、Nav2、MCAP 和原生库实验使用 Jazzy 开发容器。静态规划单独设置 ROS 域，仅请求路径，无速度输出。在线导航仍在规划中。
- 目录按任务命名。复测时在 `data/perception/` 或 `data/navigation/` 下使用新的 `YYYYMMDD_<experiment>/runN/`，临时编译和一次性验证可用 `mktemp -d`。输入地图、标签和旧实验输出保持原样。
- 保留有复核价值的结果时，在 [docs/reports](../docs/reports/) 下另记版本、输入摘要、参数、测量值和局限。历史报告引用的数据与图表保留在原位置。原始录包、完整地图和构建目录留在本机。
