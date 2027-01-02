# navlab_mapping

本目录负责维护机器人附近的局部地图、拼接离线点云、接入可选的建图后端，并导出定位与导航所需的地图。当前由[独立记录节点](scripts/map_recorder.py)调用[累计点云与轨迹记录器](navlab_mapping/recorder.py)支持基础拼图和轨迹保存，通过 `archive_stride` 可额外归档机体系点云。[离线入口](navlab_mapping/offline.py)支持 RTAB-Map、原生 GLIM GPU、原生 KISS-SLAM、已有轨迹导入和可选 HBA。滚动局部地图和导航地图转换仍在规划中。

[地面标签校验](../navlab_perception/README.md)只读已导出的地图与独立分割归档，不改变 `navlab.map.v1`。

## 地图如何生成

[离线后端设计](../../docs/backend_design.md)说明配对观测复用、原生 SLAM 接入、结果导出和对照实验。

| 功能 | 输入 | 输出 |
| --- | --- | --- |
| 基础拼图 | 单帧点云与对应的前端位姿 | `odom` 下覆盖已观测区域的累计点云地图 |
| 多帧融合与可选近距过滤 | 逐帧机体系扫描和前端轨迹 | `fusion/` 下可单独导出的点云和原轨迹 |
| 可选的全局优化 | 历史观测及位姿约束 | 修正后的轨迹与重新拼接的全局地图 |
| 三维地图导出 | 选定的建图阶段目录和地图名称 | 独立保存的定位点云、轨迹和版本清单 |

滚动局部地图与分层导航地图的预期输入输出见[规划中的模块](../../docs/module_io.md#规划中的模块)。[单层栅格投影](../../experiments/navigation/grid.py)仅供 04 静态规划实验使用。

基础拼图按点云参考时刻匹配[里程计位姿](../navlab_localization/README.md)，将每帧点云从机体系变换到统一坐标系后累积。该过程不依赖全局优化，前端的累计漂移也会保留在地图中。

需要减小全局漂移时，可接入独立后端，也可使用完整 SLAM 框架的原生后端。当前建图后端离线修正历史位姿并重新拼图。在线使用先验地图时，[定位节点](../../docs/localization_interfaces.md#2-ros-2-话题)默认发布 `map → odom`，里程计保持 `odom → base_link` 连续。若已有其他节点发布全局修正，给定位节点设置 `publish_tf:=false`。

## 点云融合

[操作手册](../../docs/workflows.md#点云融合) · [融合实现](navlab_mapping/fusion.py) · [楼梯踏面与板底复核](../../docs/reports/forward_lidar/fusion.md)

离线 LIO 前端选「无后端、不精化」时可更换点云融合方式。前端始终保留首点图。多帧处理读取 `frontend.tum` 和按纳秒时间戳配对的 `clouds/<ns>.pcd`，用原始 `odom → base_link` 位姿把每帧点变换到 `odom`。默认体素边长 0.05 m，复用归档时默认沿用原值。

- `first` 保留每个体素首次写入的点，不另建融合阶段。
- `multiframe` 每帧每个体素只取第一个实测点，跨帧求均值后选离均值最近的实测点。距离相同取较早帧。单帧体素也保留，每个体素仍只有一个代表点。
- `near20` 先执行多帧融合，再在 12 cm 内查询最多 32 个近邻。只比较观测距离小于当前点 2/3 的邻居。若当前点的支持帧数低于这些邻居中最大值的 20%，就删除该点。没有符合条件的邻居则保留。观测距离按代表点所属帧的机体原点计算。此选项使用 SciPy，无法区分楼梯板的两面。

近距过滤可能跨越后续的二维栅格边界，删空曾有实测点的格子。遇到成片空白时先[核查采集覆盖与过滤影响](../../docs/reports/auto_floors/coverage.md)。可在宿主机用 [PCT 自动分层](../../docs/workflows.md#pct-自动分层)独立生成楼层截面，结果不写回定位地图的预留字段。

`fusion/run.json` 用 `input_run` 指向原前端，`fusion` 对象记录方法、版本、过滤前体素数、帧投票总数和可选过滤参数。输出为 `map.pcd` 和未经修改的 `frontend.tum`，若有 `ground_truth.tum` 也复制供独立评分。融合目录不复制扫描，故其 `archive_stride` 为 0。缺帧、姿态非法或点云损坏时中止，未完成的融合不进入地图列表。导出沿用 `navlab.map.v1`，方法记录在 `source.fusion`，旧地图无需迁移。

## 保存与复用

默认保存估计轨迹和降采样 PCD，并记录坐标系、分辨率和数据来源。累计地图无法还原每帧观测，因此保留原始传感器包，按需选择额外的中间数据。

- **关键帧**保留点云、时间戳和对应位姿，供支持关键帧输入的后端重复优化。
- **前端 rosbag**保留逐帧点云与位姿，供独立后端按原话题回放。未录制时可从原始数据重新运行前端。

[评估模块](../navlab_evaluation/README.md)读取导出结果。供导航使用的地图需明确全局原点和楼层关系，使定位点云与导航栅格在同一全局参考系中对齐。

[记录节点](scripts/map_recorder.py)按完全相同的时间戳配对 `/lio/odom` 和 `/lio/cloud_body`。读包时通过 `/mapping/paired` 确认已入图或明确标记为初始化的时间戳，读包结束时用 `/mapping/finish` 请求保存。`run.json` 分别记录入图帧数 `paired` 和初始化帧数 `initializing`，两者之和应与预期输入帧数相同。完整结果包含 `map.pcd`、`trajectory.pcd` 和 `frontend.tum`。有订阅时每隔至少 5 秒发布一次最多 10 万点的 `/mapping/preview`，读包正常保存完成时，若开启可视化，则在同一话题保留完整降采样点云供 RViz 显示。预览采样不改变磁盘地图。

## 三维定位地图库

`data/` 保留每次实验的原始输出。选定一份结果后，用根菜单「地图管理 → 建图结果 → 导出为定位地图」或 `./navlab.sh maps export RUN NAME` 将它复制到 `maps/NAME/v001/`。同名再次导出自动递增，历史版本保持不变。`maps info`、`maps check`、`maps view` 接受名称或明确的 `NAME/v001`。只给名称时读取编号最高的版本，复现实验应固定版本号。

- **选图**　`./navlab.sh maps runs` 按 PCD 修改时间倒序列出 `data/` 中的结果，可追加多个关键词。检查数据包、算法和配对帧数。单路线实验可直接选择 `frontend/`、`fusion/`、`backend/` 或 `hba/` 阶段目录。批量实验的 `raw/<前端>/<时间戳>/` 是前端全帧结果，`results/<路线>/` 使用选出的共同帧和该路线最终轨迹。导出始终使用所选目录的 `map.pcd`，不会选取同目录的 `baseline.pcd` 或 `rtab.pcd`。
- **导出**　默认接受 `complete`。限帧结果和手动停止的仿真需要确认或显式加 `--allow-partial`。中断的读包、配对数不符、损坏的点云和轨迹均拒绝导出。导出和校验使用 Python 3.11+ 及 NumPy，可在宿主机或 Jazzy 容器执行。RViz 预览才需启动 ROS。
- **复用**　每个版本独立保存二进制 XYZ `map.pcd`、对应的 `frontend.tum` 或 `optimized.tum` 和 `run.json`。无需保留原实验目录即可加载。地图只包含估计结果。真值轨迹、原始扫描和后端数据库留在实验目录。

[地图清单](navlab_mapping/catalog.py)使用 `navlab.map.v1` 格式，沿用已保存地图查看器的 `run.json` 入口。

| 字段 | 含义 |
| --- | --- |
| `id`、`created_utc` | 名称和版本、UTC 导出时刻 |
| `source_run`、`source` | 原实验路径及其运行清单快照，含传感器来源、前端和可选后端 |
| `map_frame`、`source_frame`、`map_from_source_xyz_xyzw` | 固定参考系 `map`、建图时的参考系、从原坐标到地图坐标的平移和四元数。当前采用单位变换，保留原点和轴向 |
| `map_voxel`、`bounds_m`、`points` | 体素边长（米）、XYZ 最小值和最大值（米）、点数 |
| `trajectory`、`paired`、`sha256` | 轨迹文件、入图帧数、点云及轨迹的 SHA-256。地图库预览前自动校验 |
| `floors`、`navigation_grids` | 预留楼层与导航栅格列表，空数组表示尚未生成。后续栅格应关联楼层并在该版本的 `map` 系中标明原点和分辨率 |

3D-BBS 直接用版本目录中的 `map.pcd` 构建临时索引，地图格式不变，无需描述子库。导出时的单位变换只定义这份静态地图的坐标。新一轮定位的 `odom` 可能从不同位置和朝向开始，实时 `map → odom` 仍需定位模块估计。不同版本之间也不能默认共用同一原点。
