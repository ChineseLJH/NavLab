# 独立实验

[文档首页](../docs/README.md) · [报告索引](../docs/reports/README.md)

在仓库根目录执行下列脚本。每组报告都列出了实际输入、依赖版本、复现命令和测量范围。实验脚本与测试留在这里，可复用的工程实现由 [src](../src/) 下的模块提供。正式模块的输入输出见[接口总表](../docs/module_io.md)。

| 实验 | 入口与输入 | 结果与复现 |
| --- | --- | --- |
| [雷达安装角对照](forward_lidar/) | [自动录包预设](../docs/recording.md)支持南北线。独立[采集](forward_lidar/record.py)按北线正序上楼或逆序下楼，[检查](forward_lidar/verify.py)读六话题 MCAP。两者与[单图规划](forward_lidar/plan.py)均可用 `--pitch-deg` 指定安装角。录制与核查默认离地 0.50 m，旧包用 `--height-m 0.70`。单图规划脚本读取 0.70 m 历史地图。另见[倒装高度评分和规划](../docs/reports/forward_lidar/height.md)。[轨迹对比](forward_lidar/compare.py)复核四组结果 | [命名、IMU 和楼梯覆盖](../docs/reports/forward_lidar/README.md) |
| [地面分割](ground_segmentation/) | [单帧](ground_segmentation/run.py)读取 03 归档，[整图](ground_segmentation/full_map.py)读取 04 Point-LIO 地图，[回放](ground_segmentation/replay_04.py)和[近场检查](ground_segmentation/near_field_04.py)读取 04 录包 | [候选方法](../docs/reports/ground_segmentation/README.md) · [整图分割](../docs/reports/ground_segmentation/full_map/README.md) · [逐帧对照](../docs/reports/ground_segmentation/replay_04/README.md) · [近场覆盖](../docs/reports/ground_segmentation/near_field_04/README.md) |
| [历史地形结果复核](terrain/) | [剖面](terrain/profile.py)读取 04 地图与两组地面标签，[评分](terrain/review.py)读取移除前的地形归档和参考掩码 | [手选剖面](../docs/reports/terrain_04/README.md) · [全图搜索](../docs/reports/terrain_04/automatic/README.md) |
| [楼梯检测](stair_detection/) | [回放](stair_detection/replay.py)用开源检测器的默认和适配参数比较同一段 04 轨迹的单帧、近期十帧和已建地图裁剪，[计分](stair_detection/summarize.py)统计连续确认提前量 | [入口检测对照](../docs/reports/terrain_04/approach/README.md) |
| [平地闭环避障](navigation/live.py) | 已有 04 地图、实时点云和在线定位，通过平台接口驱动 Gazebo | [临时加箱与无箱对照](../docs/reports/avoidance/README.md) |
| [Nav2 插件对照](navigation/nav2_trial/) | [闭环脚本](navigation/live.py)可选平滑和 MPPI，[统计](navigation/compare.py)读取已评分的加箱归档 | [控制器对比及编译步骤](../docs/reports/mppi/README.md) |
| [单层导航](navigation/) | [投影](navigation/grid.py)读取 04 地图，[静态规划](navigation/run.py)调用 Nav2，可选读入 03 定位结果 | [路径和拱门验证](../docs/reports/navigation_04/README.md) |
| [点云融合对照](forward_lidar/multiframe.py) | 从带完整逐帧归档的 Point-LIO 地图生成多档支持帧数和近距阈值结果。与[单路线建图](../docs/workflows.md#点云融合)共用融合实现 | [踏面与板底复核](../docs/reports/forward_lidar/fusion.md) |
| [单图机身硬约束](traversability/north_body.py) | 北线上楼点云和同一张 PCT 图，复核跨层往返时机身扫过范围 | [高度、侧向余量与失败记录](../docs/reports/forward_lidar/body.md) |
| [PCT 自动分层](traversability/auto_floors.py) | 从原坐标系的 XYZ 点云提取楼层候选，自动选点并双向搜索 | [九份点云的分层与规划结果](../docs/reports/auto_floors/README.md) · [逐层扫描与跨层路径](../docs/reports/auto_floors/loops.md) |
| [三维可通行性](traversability/) | [PCT 层析](traversability/tomograms.py)和 [DFKI 扩展](traversability/expand.sh)读取同一份 04 完整点云，[路径查询](traversability/routes.py)使用三维目标 | [跨层与封路复核](../docs/reports/traversability_04/README.md) |

## 运行与归档

- 从仓库根运行 `./navlab.sh test` 构建工程并检查实验单元测试。完整数据回放、独立开源检测器编译和 Nav2 路径验证按上表对应报告执行。
- ROS 2、Nav2、MCAP 和原生库实验使用 Jazzy 开发容器。静态规划单独设置 ROS 域，仅请求路径，无速度输出。闭环实验另用空闲 ROS 域，向仿真平台发送速度。
- 目录按任务命名。复测时在 `data/perception/` 或 `data/navigation/` 下使用新的 `YYYYMMDD_<experiment>/runN/`，临时编译和一次性验证可用 `mktemp -d`。输入地图、标签和旧实验输出保持原样。
- 保留有复核价值的结果时，在 [docs/reports](../docs/reports/) 下另记版本、输入摘要、参数、测量值和局限。历史报告引用的数据与图表保留在原位置。原始录包、完整地图和构建目录留在本机。
