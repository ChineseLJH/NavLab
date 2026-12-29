# NavLab 实验报告

[文档首页](../README.md) · [复现实验的代码](../../experiments/README.md) · [运行手册](../workflows.md)

报告记录各次实验使用的版本和输入。复现当前工程时，先按[运行手册](../workflows.md#第一次使用)准备环境，再看对应报告的依赖和命令。

## 建图和定位

| 要回答的问题 | 报告 | 阅读时注意 |
| --- | --- | --- |
| 五个前端的精度和耗时如何比较 | [04 前端整包回放](../mapping_experiments.md#五个前端的整包测试) | 轨迹误差按 2,743 个共同位姿统计，耗时按前端逐帧统计 |
| 优化轨迹后地图是否更准 | [首次横评](backend_04/README.md) · [复测](backend_04/README.md#统一批量入口复测) · [指标 CSV](backend_04/source_run/metrics.csv) | 五条路线产生 18 组结果，地图比较使用 275 个共同时间戳 |
| 起点已知时哪种配准适合跟踪 | [03 持续定位](localization_03/README.md) | 04 建图，03 查询。两次录制的起点和路线相同 |
| 未知初值时如何定位 | [3D-BBS 和精配准](bbs_initialization/README.md) · [与 Scan Context 对照](bbs_initialization/comparison/README.md) | 区分静止冷启动、同路线回放和跟踪丢失。Scan Context 仅作实验对照 |

## 感知和导航

| 要回答的问题 | 报告 | 阅读时注意 |
| --- | --- | --- |
| 单帧和完整地图怎样提取候选地面 | [首轮对比](ground_segmentation/README.md) · [完整 PCD](ground_segmentation/full_map/README.md) · [04 逐帧回放](ground_segmentation/replay_04/README.md) | 输出逐点标签。参与拟合的踏面仍保留在原始点云中 |
| 离雷达很近的区域能看到多少 | [04 近场覆盖](ground_segmentation/near_field_04/README.md) | 参考区域缺少回波时无法计算识别率 |
| 楼梯几何能恢复多少 | [手选剖面](terrain_04/README.md) · [整图自动搜索](terrain_04/automatic/README.md) | 整图检出三段候选，第三段踏面参考点覆盖率为 43.95%，边界仍不完整 |
| 靠近入口时能否提前发现楼梯 | [上行回放](terrain_04/approach/README.md) | 分开看实时观测和预建地图裁剪。提前量按越过首级前沿的时刻计算 |
| 给定目标后路径能否绕障、穿过拱门 | [单层规划和拱门复核](navigation_04/README.md) | 使用固定高度带和假设半径，验证范围限于静态路径 |

## 复现前先分清输入

- **04 完整地图**指 `maps/building_full/v001`，由 Point-LIO 前端的 2,752 个配对帧生成，共 2,509,225 点。后端报告中的 275 帧对照图单独用于比较算法。
- **03 查询数据**取自另一次录制。需要逐帧扫描的测试使用带 `clouds/` 的前端归档。仅有累计 PCD 时无法还原时序。
- **楼梯回放**中的预建地图来自同一次录制，包含后来才采集到的点。评估自主探索时应看单帧或最近十帧两组。

仓库提供报告、图表、摘要及部分复现索引。原始录包、版本地图和大体积运行结果由本地保存，详见[目录用途](../workflows.md#结果放在哪里)。
