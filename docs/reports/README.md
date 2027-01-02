# NavLab 实验报告

[文档首页](../README.md) · [复现实验的代码](../../experiments/README.md) · [运行手册](../workflows.md)

报告记录各次实验使用的版本和输入。复现当前工程时，先按[运行手册](../workflows.md#第一次使用)准备环境，再看对应报告的依赖和命令。

[按预设重录](../recording.md) · [北线各角度与包名](forward_lidar/README.md#北线录包与参数) · [南线旧编号与包名](forward_lidar/README.md#南线历史录包)。历史 04 为南线水平 0.70 m、带噪声 IMU，03 为同安装的理想 IMU 录包，有缺样。重录不会生成旧归档路径。

## 建图和定位

| 要回答的问题 | 报告 | 阅读时注意 |
| --- | --- | --- |
| 多帧融合或近距过滤会删掉踏面吗 | [楼梯踏面与板底复核手册](forward_lidar/fusion.md) | 区分地图代表点、路径取高和仿真模型首交，附两份归档回归记录 |
| 竖装后的走廊漂移能否纠正 | [全帧 RTAB-Map 与 HBA](forward_lidar/backend.md) | 二楼局部位移和全程误差分别评估 |
| 30° 和 45° 斜装各有什么影响 | [北线斜装实测](forward_lidar/tilt.md) | 同路线带噪声上楼，独立建图，在各自地图上往返查询 |
| 倒装从 0.70 m 降到 0.50 m 后精度如何 | [全帧前端与后端对比](forward_lidar/height.md) | 同路线、两种安装高度、四个处理阶段 |
| 倒装能否兼顾走廊和楼梯 | [北线倒装对照](forward_lidar/inverted.md) | 同一上楼路线，独立建图和双向查询 |
| 单图加机身约束能往返四楼吗 | [北线上楼图双向复核](forward_lidar/body.md) | 保留原端点失败记录，比较三档侧向余量与两档顶部高度 |
| 竖装向前后能看到脚下的台阶吗 | [北线上下楼录包、IMU 与踩坑记录](forward_lidar/README.md) | 按方向和高度核查踏面，路线也有变化 |
| 五个前端的精度和耗时如何比较 | [04 前端整包回放](../mapping_experiments.md#五个前端的整包测试) | 轨迹误差按 2,743 个共同位姿统计，耗时按前端逐帧统计 |
| 优化轨迹后地图是否更准 | [首次横评](backend_04/README.md) · [复测](backend_04/README.md#统一批量入口复测) · [指标 CSV](backend_04/source_run/metrics.csv) | 五条路线产生 18 组结果，地图比较使用 275 个共同时间戳 |
| 起点已知时哪种配准适合跟踪 | [03 持续定位](localization_03/README.md) | 04 建图，03 查询。两次录制的起点和路线相同 |
| 未知初值时如何定位 | [3D-BBS 和精配准](bbs_initialization/README.md) · [与 Scan Context 对照](bbs_initialization/comparison/README.md) | 区分静止冷启动、同路线回放和跟踪丢失。Scan Context 仅作实验对照 |

## 感知和导航

| 要回答的问题 | 报告 | 阅读时注意 |
| --- | --- | --- |
| 单帧和完整地图怎样提取候选地面 | [首轮对比](ground_segmentation/README.md) · [完整 PCD](ground_segmentation/full_map/README.md) · [04 逐帧回放](ground_segmentation/replay_04/README.md) | 输出逐点标签。参与拟合的踏面仍保留在原始点云中 |
| 离雷达很近的区域能看到多少 | [04 近场覆盖](ground_segmentation/near_field_04/README.md) | 参考区域缺少回波时无法计算识别率 |
| 楼梯几何能恢复多少 | [手选剖面](terrain_04/README.md) · [整图自动搜索](terrain_04/automatic/README.md) | 历史版本检出三段候选，第三段踏面参考点覆盖率为 43.95%，边界仍不完整 |
| 靠近入口时能否提前发现楼梯 | [上行回放](terrain_04/approach/README.md) | 原三组对照已归档，当前仅回放开源检测器。提前量按越过首级前沿的时刻计算 |
| 自写前视和 MPPI 在哪些弯道走得不同 | [同路径轨迹叠图](search/paired.md) | 室外固定路线加箱复跑、二楼禁行格与净空复核 |
| 目前默认怎样运行导航 | [MPPI 默认配置复测](search/defaults.md) | 编译、室外新障碍改道、室外到四楼和独立评分 |
| 纯平滑能消掉多少折角 | [原始 A* 与纯平滑](search/smoothing.md) | 加箱改道与跨层路线放大图、分段回退及 MPPI 跟踪轨迹 |
| A* 原路径更顺吗，跨层能接 MPPI 吗 | [原始路径与跨层控制](search/README.md) · [同路径前视与 MPPI](search/controller.md) | 室外和跨层同输入搜索，分段平滑与在线 MPPI 控制 |
| 用已建地图能在线走到顶楼吗 | [室外到四楼主厅](tower/README.md) | 新启动 Gazebo，用在线估计跟踪已有 PCT 路线，自由载体模拟升降 |
| 原路径被新障碍堵住后能否绕行 | [Gazebo 平地闭环避障](avoidance/README.md) | 在线定位和激光点云驱动平台，按真值与场景几何独立评分 |
| 怎样减少绕行时的急转和顿挫 | [路径平滑与 MPPI 全向控制](mppi/README.md) | 沿用加箱场景，分开测量指令、实际运动、跟踪与开销 |
| 下位机如何限速和处理断流 | [Gazebo 平面控制 v1](platform.md) | 对照插件执行速度和真值位移，未接入导航控制器 |
| 给定目标后路径能否绕障、穿过拱门 | [单层规划和拱门复核](navigation_04/README.md) | 使用固定高度带和假设半径，验证范围限于静态路径 |
| 保留孤立空格中的实测点后，楼层截面有何变化 | [历史保点与自动分层](auto_floors/keep.md) | 北线 near20 同一归档，同坐标网格，保留原实验 |
| 固定 near20 后补扫能否缩小缺口 | [北线二、三楼补扫](auto_floors/survey.md) | 三楼最大连通区增加 34.23 m²，一、四楼缩小，第三段楼梯仍有高度偏差 |
| 截面缺口与采集路线有什么关系 | [融合前后覆盖与遮挡](auto_floors/coverage.md) | 对照 2,093 帧前端归档，抽查二、三楼各一处视线，区分楼板开口与缺测 |
| 绕行四楼后，主厅缺点和规划路径如何变化 | [逐层绕行与跨层路径](auto_floors/loops.md) | 原版 near20 下四楼主厅空格从 30 个降至 0 个，8 次查询有解，第三段踏面高度仍有偏差 |
| 机腹会不会擦台阶，转弯离墙多远 | [楼梯与转角的机身碰撞复核](stair_body/README.md) | 将采集真值与 PCT 双向路径分别对照楼体网格，区分机腹、侧向与顶部间隙 |
| 雷达光心与机身前缘齐平能通过吗 | [前缘雷达与长方体复核](stair_body/front.md) | 两趟上楼轨迹，分别保留光心和机身中心路线，另估算机身自遮挡 |
| 单帧会漏掉机腹下的台阶吗 | [另一趟上楼录包逐帧复核](stair_body/README.md#v3-独立上楼录包) | 对比单帧和最近五帧在采集位置的观测，楼体网格仅作评分 |
| 不填楼层高度能否跨层寻路 | [PCT 自动分层与双向规划](auto_floors/README.md) | 八份完整点云都得到四层候选，其中两份首尾层双向有解。测试点自动选取，未验证落足 |
| 无楼梯标签能否跨层规划 | [PCT 与 DFKI 对照](traversability_04/README.md) · [回波与 HBA](traversability_04/stair_audit/README.md) | 前两段未通。三至四楼 PCT 双向有解，抽查路径高度来自楼梯板底面 |

## 复现前先分清输入

- **04 完整地图**指 `maps/building_full/v001`，由 Point-LIO 前端的 2,752 个配对帧生成，共 2,509,225 点。后端报告中的 275 帧对照图单独用于比较算法。
- **03 查询数据**取自另一次录制。需要逐帧扫描的测试使用带 `clouds/` 的前端归档。仅有累计 PCD 时无法还原时序。
- **楼梯回放**中的预建地图来自同一次录制，包含后来才采集到的点。评估自主探索时应看单帧或最近十帧两组。

仓库提供报告、图表、摘要及部分复现索引。原始录包、版本地图和大体积运行结果由本地保存，详见[目录用途](../workflows.md#结果放在哪里)。
