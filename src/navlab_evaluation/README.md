# navlab_evaluation

本目录负责独立评估里程计与建图结果，输出轨迹误差、地图质量和资源开销的对比报告。当前支持[轨迹显示](scripts/trajectory_view.py)和[离线轨迹对比](scripts/evaluate_trajectory.py)。

[评估报告索引](../../docs/reports/README.md)收录各批次的输入与口径。历史实验的[复核脚本](../../experiments/terrain/review.py)独立读取已生成的地形与仿真参考掩码，输出 scores.json 与楼梯剖面，不参与前端求解或地图生成。

[平地控制对照](../../docs/reports/mppi/README.md)另用[实验统计脚本](../../experiments/navigation/compare.py)读取闭环归档的控制计时、真值、规划与独立几何评分。

## 数据来源

- **参考轨迹**来自独立测量或仿真真值。仿真中从 `/ground_truth/odom` 提取，并按外参换算到与估计轨迹相同的机体参考点。评估结果不参与位姿估计。
- **估计结果**包括前端轨迹和累计点云地图。启用全局优化时，另存最终修正后的历史轨迹和地图。缺失的结果明确标记。
- **运行记录**包含数据来源、算法版本、配置、坐标系、时间基准、地图分辨率与资源开销。不同运行的结果分开保存。

轨迹采用带时间戳的 TUM 格式，点云地图采用 PCD 格式。基础拼图使用 `odom`，全局优化结果使用 `map`。评估直接读取导出文件，无需为每次运行保留完整前端数据包。

[点云融合](../navlab_mapping/README.md#点云融合)沿用前端轨迹。单路线融合只做一次前端轨迹评分，不生成融合前后地图 F1。比较融合效果时需另查点云覆盖和表面来源，见[楼梯复核手册](../../docs/reports/forward_lidar/fusion.md)。

## 比较原则

对齐时间、参考点和坐标系后，分别观察绝对误差、相对运动误差和累计漂移。比较优化前后的轨迹时使用相同采样时刻，并报告有效覆盖范围和中断情况。

地图比较使用相同的观测区域、分辨率和视角，关注结构重影、几何一致性和覆盖程度。性能比较注明硬件、处理范围和计时边界，分开报告单个模块与完整流程的耗时及资源占用。

## 使用方式

在已加载工作区的开发容器内执行以下命令，可评估最近一次 FAST-LIO2 结果。其他前端替换对应的目录名。

```bash
ros2 run navlab_evaluation evaluate_trajectory "$(ls -td data/fastlio2/*/ | head -1)"
```

读包节点提取 `ground_truth.tum`。也可传入 `--truth 文件路径`。评估使用首个共同位姿对齐，位置线性插值，姿态球面插值，不外推，不跨越超过 0.1 秒的真值空缺。输出 `evaluation.json` 和 `trajectory.png`。RViz 的黄色轨迹仅用于目视对照。

## 五条路线的批量评估

在项目根目录运行 `./navlab.sh benchmark bags/building_full_south_upright_ascent_noisy`，或用 `./navlab.sh report 批次目录` 从已有批次重新生成报告。详见[准备与启动方式](../../docs/backend_design.md#一次运行五条路线)。

[评估器](navlab_evaluation/benchmark.py)读取相同时间戳的位姿和点云，使用首姿变换同时对齐轨迹和地图。批量评估要求真值时间戳精确匹配。参考地图用对应的原始点云和真值位姿重建。估计图与参考图双向计算 10 cm 内近邻覆盖率，再取调和平均得到 F1。无匹配时为零。对于经过裁剪的点云，评估器先按相同的原始观测重新拼图。

`metrics.csv` 汇总位置、姿态、地图指标与相对于批次根目录的 PCD 路径。`errors.csv` 使用原始时间戳秒数，图表横轴为相对首个共同位姿的秒数。`evaluation.json` 保留纳秒时间、结果来源和各阶段指标。HTML 内嵌切片，地图视窗固定为当前巡航建筑的二楼、四楼与侧视区域。其他场景需调整显示范围。原始观测和真值不随报告网页导出。

静态报告在同一目录生成 `curves.png`、`map_2f.png`、`map_4f.png` 和 `map_side_view.png`。旧批次的图片沿用原名，查看时按该批次的 README 打开。

## 运行统计

| 结果文件 | 含义 |
| --- | --- |
| `timing.csv` | 按 `stamp_ns` 合并各进程明细，保留初始化和未配对记录 |
| `performance.json` | 分阶段的平均值、P50、P95、P99、最大值及超过 100 ms 的次数，另含 CPU、内存和积压统计 |
| `source.json` | 正常读包结束后的发送与确认数、首帧发送到末帧确认耗时和吞吐量 |
| `frontend.json` | 前端退出时记录处理帧数、适配器调用平均与 P95 耗时、进程峰值常驻内存 |
| `run.json` | 地图导出状态、配对数、最大时间间隔、点数、拼图耗时和记录进程峰值常驻内存 |

前端计时包含点云转换与配准，拼图计时覆盖触发配对的回调到入图完成。两者都不含落盘耗时。工作区 `log/` 由 colcon 生成，记录包发现、构建和安装过程。

[公共计时模块](navlab_evaluation/performance.py)在运行中逐帧写入各进程的 `*_timing.csv`，在读包保存完成或启动进程正常退出时汇总。使用同一主机的单调时钟计时。初始化帧在明细中标为 `initializing`，不计入正常帧耗时分布。

- `frontend_ms` 覆盖前端适配器调用，`imu_wait_ms` 是回调接收后至进入适配器前的等待和准备时间，`mapping_ms` 是实际入图耗时。
- `end_to_end_ms` 从读包节点发出点云开始，到记录器入图为止，包含传输与等待，不含 RViz 和文件保存。仿真无读包节点时用 `callback_to_map_ms`。离线模式允许多帧并行，判断 10 Hz 实时性时应看实时模式的超时数、缺帧和积压。
- `pending_scans` 是前端等待同步的扫描数。`in_flight` 是读包端尚未收到确认的扫描数，包含当前帧。两者不代表 DDS 内部队列长度。
- CPU 占用按首末记录之间的进程 CPU 时间与实际时间之比计算，100% 对应一个逻辑核。峰值常驻内存以 KiB 计。

先验地图定位的评分由[定位回放](../../docs/localization_interfaces.md#离线接口)独立生成。自动初始化时只评估首次得到修正量之后的轨迹，比较方法时同时检查起始时间和跳过的更新数。耗时和资源统计覆盖全部尝试，包括首次成功前的搜索超时。

[搜索与跨层控制对照](../../docs/reports/search/README.md)单独统计原始路径、仿真真值运动和地图系扫掠余量。`score_tower.py --output 新文件` 可复核旧版跨层记录，保留原评分。[同路径对照](../../docs/reports/search/controller.md)按 plugins.json 的 controller 区分计时文件，旧版跨层插件记录缺省为 MPPI。室外 settings.json 新增 controller，旧记录按 mppi 布尔值区分前视和 MPPI。[室外固定路径模式](../../docs/reports/search/paired.md)按 settings.json 的 planner=replay 识别，replan_pos 是第二条归档路线首点。平台碰撞与步态未在该实验验收。
