# 04 三维可通行性与跨层路径

[报告索引](../README.md) · [南线水平 0.70 m · 04 录包对照](../forward_lidar/README.md#南线历史录包) · [选型](../../traversability.md) · [全部请求](queries.csv) · [测量与参数](audit.json) · [实验代码](../../../experiments/traversability/)

2026-12-30，NavLab 基线 `ee3ba57`，独立实验 v1。**PCT 在三楼与四楼之间双向搜索有解。两套方案均未打通一楼到四楼。** DFKI 用于生成可通行图，图搜索由实验脚本完成。全程不发速度，没有验证四足运动。

> [v2 回波追溯与全量 HBA 对照](stair_audit/README.md)发现，三至四楼往返路径在踏面中心区取到的高度来自楼梯板底面。下文保留 v1 的历史测量。高度接近参考值不能证明观测到了可落足的踏面。

![室外路径与三段楼梯踏面复核](comparison.png)

## 路径复核

同一份 `maps/building_full/v001/map.pcd`，Point-LIO 04 全量地图，2,509,225 点。使用 map 系米制地面 XYZ。两者都未读取逐点标签、楼梯入口、采集轨迹或仿真真值来算路。室外起点 (0.05, 0.05, −0.67)，入口 (33.05, 0.85, −0.64)，绕障目标 (28.05, −11.95, −0.67)。二至四楼用同一 XY (36.05, −10.35)，高度分别为 0.80、2.22、3.78 m。水平取所在栅格，垂向偏差限 0.10 m，不回退到其他楼层。

| 查询 | PCT Building + 原生 A* | DFKI 10 cm + Dijkstra |
| --- | --- | --- |
| 室外到入口 | [33.85 m](building_arches.csv)，穿三座门 | [35.16 m](dfki10_arches.csv)，从第二座门外绕行 |
| 室外绕障 | [33.14 m](building_detour.csv)，最近圆柱余量 0.339 m | [33.03 m](dfki10_detour.csv)，最近圆柱余量 0.312 m |
| 门柱目标、C4 未知目标 | 均无对应高度的地面 | 均无对应节点 |
| 一至二、二至三、室外至四楼及反向 | 端点有效，搜索无解 | 室外扩展图未覆盖高层端点 |
| 三至四楼及反向 | [上行 41.55 m](building_up34.csv)，[下行 41.57 m](building_down43.csv) | 从三楼独立扩展也未覆盖四楼目标 |

- 长度为三维栅格中心折线长度，不含请求点到栅格中心的偏差。圆柱只用于事后检查。按[场景](../../simulation_notes.md)的初始位置 (−26, 6, 0.70) 和零偏航近似对齐 30 个圆柱，计算到折线段的最短水平距离，扣除圆柱半径和 0.30 m 假设机身半径。绕障请求的直线余量为 −0.327 m。未补偿里程计漂移，不能作为实机安全距离。
- 复用 [C4 截面方法](../navigation_04/README.md)，PCT 穿过三座门时，最近侧余量分别为 0.619、0.340、0.259 m，范围内最低上方回波为 1.991、1.814、1.738 m。DFKI 10 cm 在第二门处 Y 约 −2.05 m，15、20 cm 对照则走门内。Dijkstra 只按长度选路，不能据此认定 DFKI 禁止穿门。
- 三至四楼两条路径的最大相邻高度差均为 0.125 m。10 个踏面参考区都有路径点，区内最接近参考高度的点偏差均小于 0.004 m。仅在负对照 `closed` 中将 |x−47.8| < 1.5、|y+5| < 0.25 m 的所有切片设为高代价并禁用连接，上下行都无解。此检查不证明每处落足或净空可行。

## 前两段为什么没连上

[复核脚本](../../../experiments/traversability/audit.py)沿用[踏面参考](../../../experiments/ground_segmentation/run.py)的中心，在 map 系按横向 ±0.8 m、纵向 ±0.25 m、垂向 ±0.10 m 取样。每格跨切片去重。表中各列统计至少命中一次的参考区数量。该口径与早期的逐点分类覆盖率不同。

| 梯段 | 参考区 | 有原始点 | 有对应 PCT 高度格 | 有代价 ≤ 20 的格 |
| --- | ---: | ---: | ---: | ---: |
| 一至二 | 10 | 10 | 10 | 4 |
| 二至三 | 11 | 6 | 7 | 1 |
| 三至四 | 10 | 10 | 10 | 10 |

第一段能看到台阶，低代价格分布不连续。第二段末五区原始点为零。格中心落入参考区时，贡献点可能在区外，所以高度格与原始点统计不同。参考区只做近似刚性对齐，需检查轨迹漂移、实际踏面位置和原始回波后才能判定缺测原因。第三段证据最完整。不能把未知格直接改成可通行。

DFKI 室外 10 cm 组扩展出 136,767 个节点，最高地面 Z 为 −0.549 m。首级附近 y = −0.45 m、|x−33.7| < 0.8 m 的 14 个节点中，7 个上游标记 UNMEASURED，2 个 STEP_HEIGHT，5 个仅部分方向可行。单独从二、三、四楼扩展，分别生成 11,971、2,344、1 个节点。四楼起点被标为 UNMEASURED。结果受种子、点云覆盖和通行条件影响。

## 参数、控制与耗时

- [PCT](https://github.com/byangw/PCT_planner/tree/35cd73fd82bcd51bc538429294af7646b2a09815) 使用原版 Tomogram 和 A*。沿用 Building 配置，参考地面改为 −0.67 m。分辨率 0.10 m，切片间距 0.50 m，高差上限 0.17 m，坡角 0.40 rad，支撑比例 0.20，最小净空 0.50 m，膨胀参数 0.20 m 和 0.40 m。CuPy 14 需显式包含 float16 头文件。按原版以半精度存图，保留代价、地面和上方高度。无地面格额外设为 50，端点取同高度最低代价格。相邻切片高差 < 0.10 m 且代价差 > 8 时按原版设置方向连接，A* 阈值 20，步代价权重 0.2。上游允许部分高代价连接格，图中低代价格数仅作诊断。未运行 ROS 包装和 GPMP 优化。
- PCT 共 11 组参数及 1 组封路。0.15、0.20、0.25 m 网格，0.25 m 切片及其与 0.20 m 网格的组合、0.20 m 高差上限均保留三至四楼双向路径。0.30 m 网格、0.10 m 高差上限、0.50 支撑比例、0.92/1.07 m 净空门限组均未得到这对路径，部分组端点已被阻断。没有一组贯通前两段。
- [DFKI](https://github.com/dfki-ric/traversability_generator3d/tree/dfa82baaea597053c192492f64641bb063de6001) 使用 MLSMapSloped、0.10 m 合并间隙、0.60 × 0.60 × 0.50 m 包围盒、0.40 rad 坡角、0.17 m 高差和 6 线程。网格原点 (−7, −23)，范围 66 × 34 m。仅保留 TRAVERSABLE 节点的有向连接，以欧氏距离加权。0.15、0.20 m 栅格及 0.20 m 高差对照也未从室外上楼。未运行 ugv_nav4d，未使用仅部分朝向可通过的节点。
- 宿主 RTX 4060 Laptop，驱动 595.112.13。PCT 默认 13 层简化至 8 × 646 × 328，预热一次后 3 次 point2map 中位 32.29 ms（含主机传输），CuPy 分配池 168.34 MiB，非显存峰值。原生 A* 三至四楼搜索 6.67 ms，不含建图和搜索器初始化。DFKI 10 cm 单次 MLS 合并含读点 0.167 s，扩展阶段含初始化 8.655 s。表中保留首轮单次查询时间，计时边界与搜索任务不同，不作速度排名。
- [请求表](queries.csv)共 19 组 × 13 项。missing 表示本组没有满足位置条件的节点，blocked 表示有节点但被拒绝，no_path 表示已搜索无解。完整输出保留在本机 `data/navigation/20261230_pct/{tomograms,graphs,paths,check}`。测量记录含输入哈希、参数与各次时间。复用同一批通行图重复运行查询（本机 repeat/），247 项去除计时后状态与数值一致，44 份成功路径 CSV 逐字节一致。未重建通行图。

## 复现

从仓库根目录开始，使用新目录。独立依赖见[源码版本](../../../experiments/traversability/sources.repos)与 [Python 版本](../../../experiments/traversability/requirements.txt)。先在 Jazzy 开发容器中准备 CPU 部分，使用系统 Eigen、Boost、PCL 1.14、GCC 和 Ubuntu 24.04 的 libcgal-dev、libgmp-dev、libmpfr-dev。本次将后三者从 Noble 软件源下载解包到实验目录的 os/，没有修改系统。构建脚本只去除 DFKI 临时编译副本中禁用的绘图头文件。PCT 两个未使用的空函数会触发编译器返回值警告。

```bash
set -e
s="$PWD/experiments/traversability"
d="$PWD/data/navigation/04_recheck"
mkdir "$d" && mkdir "$d/deps" "$d/os"
vcs import "$d/deps" < "$s/sources.repos"
cp maps/building_full/v001/map.pcd "$d/input.pcd"
# 已安装上述三个开发包时可跳过本行。apt 需要有效的 Noble 软件包索引。
(cd "$d/os" && apt-get download libcgal-dev libgmp-dev libmpfr-dev && for p in *.deb; do dpkg-deb -x "$p" .; done)
(cd "$d" && bash "$s/build.sh" && bash "$s/expand.sh" graphs)
```

再在可使用 NVIDIA GPU 的宿主机仓库根目录执行。使用相同共享数据目录，需 uv 和 Noto Sans CJK 字体。无需启动 ROS 或 Gazebo。

```bash
set -e
s=experiments/traversability
d=data/navigation/04_recheck
uv venv --python 3.12 "$d/venv"
py="$d/venv/bin/python"
uv pip install --python "$py" -r "$s/requirements.txt"
"$py" "$s/tomograms.py" "$d" "$d/tomograms"
"$py" "$s/routes.py" "$d" "$d/tomograms" "$d/paths"
"$py" "$s/audit.py" "$d" "$d/check" ~/Datasets/Gazebo/models/legbot/BuildingFull/model.sdf
"$py" "$s/plot.py" "$d" "$d/check"
```
