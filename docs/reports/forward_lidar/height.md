# 倒装雷达 0.50 m 与 0.70 m 全帧对照

[录包参数](README.md#北线录包与参数) · 北线上楼，180° 倒装，0.50 m 和 0.70 m，带噪声 IMU。[自动录制](../../recording.md)用 `./navlab.sh record-preset north_inverted_50 north_inverted_70`。

2026-12-30 · v7 · NavLab `ee3ba57` 加[本轮独立实验脚本](../../../experiments/forward_lidar/) · BuildingFull · Gazebo · Point-LIO

[0.70 m 历史数据索引](mount_archive_v1.csv) · [0.50 m 时序和踏面](inverted_h50cm.json) · [原倒装对照](inverted.md) · [机身检查](body.md)

## 采集与历史数据

本轮保留 0.70 m 倒装北线上楼的原始 MCAP、前端归档和 v001 地图，复用其全部 2,095 个入图帧重新运行后端。0.50 m 重新录制一次。两组均走北线同一组 43 个航点，雷达绕机体 +Y 轴倒装 180°，保持扫描原点和仿真 IMU 重合。写包前将传感器 XYZ 转为 (−X, Y, −Z)，公共话题仍在载体系。实机若使用随雷达倒装的内置 IMU，需要另按实测外参处理。

- 0.70 m 为 `building_full_north_inverted_ascent_noisy`，前端批次 `20261230_101102_232445`。
- 0.50 m 为 `building_full_north_inverted_h50cm_ascent_noisy`，前端批次 `20261230_110108_994445`。
- 各组数据分别位于 `bags/<同名目录>/`、`maps/<同名目录>/v001/` 和 `data/mapping/<同名目录>/<批次>/frontend/`。两组的后端和评估位于 `data/north/inverted_height_v7/{h70,h50}/`。大文件均在本机，未提交 Git。
- 历史版本另存于 `data/north/inverted_height_v7/h70/config/`，包含原模型、场景、南北航线、北线录制和检查脚本、倒装采集配置与索引。30°、45°、90° 上楼和 90° 下楼原数据保留。工作区根目录运行 `sha256sum --quiet -c data/north/archive_mounts_v1/files.sha256` 可检查五组历史数据的 11,221 个文件。此清单用于校验，不提供异地备份。

新航线将历史世界系 Z 整体下移 0.20 m，保持水平路线、姿态控制、运动限幅与带噪声 IMU 参数。起点 (−26, 6, 0.50) m，四楼目标 (15, −4.5, 4.94) m。高度指平地扫描中心到地面的标称距离，楼梯段由航点插值。机身碰撞范围独立设置。仿真使用无重力载体，按真值控制采集。

| 采集指标 | 0.70 m | 0.50 m |
| --- | ---: | ---: |
| 点云帧数 | 2,096 | 2,094 |
| 200 Hz IMU 条数 | 41,920 | 41,899 |
| 去重力加速度峰值 m/s² | 0.639 | 0.640 |
| 入图帧数 | 2,095 | 2,093 |
| 一至二 / 二至三 / 三至四楼踏面命中 | 800 / 880 / 800 | 800 / 880 / 800 |

两包每帧都有同戳 IMU 和真值，首帧用于前端初始化。0.50 m 的静止加速度三轴标准差为 0.00978～0.01035 m/s²，角速度为 0.000772～0.000799 rad/s。踏面按[历史真值投影窗口](README.md#踏面覆盖)统计，两组均全部命中。

## 评估方法

Point-LIO 前端体素 30 cm，归档间隔 1，地图体素 5 cm。每个高度在同一份机体系点云和初始轨迹上独立跑直接 HBA 和 RTAB-Map 再接 HBA，保留串联中间的 RTAB-Map 输出。[RTAB-Map 配置](../../../src/navlab_mapping/config/rtab.json)采用 ICP 与空间邻近，HBA 两层、两线程。真值仅用于采集控制和事后评估，未作为后端约束。

[评分脚本](../../../experiments/forward_lidar/height_eval.py)按各自首个共同位姿对齐，逐帧精确匹配时间戳。位置 RMSE 为三维欧氏距离的均方根，高度单算 Z。每个高度用同组扫描按真值重建独立参考图，地图 F1 衡量双向 10 cm 近邻覆盖率。两趟噪声和时间戳不同，地图 F1 不能代替跨趟定位验证。

## 精度与地图

建议保留 0.50 m 倒装的纯 Point-LIO 作为当前仿真基线。两种高度各录一趟，前端全程位置 RMSE 只差 0.027 cm，不能据此给安装高度排优劣。0.50 m 的 RTAB-Map 在这次位置评分中领先约 1 mm，终点误差却增加 1.29 cm，地图 F1 降低 0.25 个百分点，固定目标通行情况相同。后端产物留在实验目录，未替换 v001。

下表误差单位为 cm。水平、Z 和三维列均为全程 RMSE。峰值和终点使用三维距离。每行都从同高度的 Point-LIO 开始，HBA 单独一行表示直接接前端。[完整评分与地图摘要](height_metrics.csv)中 front、back、direct、final 依次对应下列四种处理。

| 高度 | 处理 | 三维 | 水平 | Z | 峰值 | 终点 | 地图 F1 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.50 m | Point-LIO | 11.57 | 6.50 | 9.57 | 26.04 | 17.74 | 81.58% |
| 0.50 m | + RTAB-Map | 11.47 | 6.03 | 9.75 | 25.99 | 19.03 | 81.33% |
| 0.50 m | + HBA | 13.59 | 10.58 | 8.53 | 19.19 | 15.06 | 80.92% |
| 0.50 m | + RTAB-Map + HBA | 14.52 | 11.49 | 8.88 | 22.27 | 16.33 | 80.57% |
| 0.70 m | Point-LIO | 11.59 | 6.53 | 9.58 | 24.38 | 15.17 | 84.07% |
| 0.70 m | + RTAB-Map | 12.10 | 7.28 | 9.67 | 25.02 | 16.77 | 83.97% |
| 0.70 m | + HBA | 15.69 | 10.27 | 11.87 | 27.88 | 19.98 | 75.93% |
| 0.70 m | + RTAB-Map + HBA | 15.74 | 10.27 | 11.92 | 28.07 | 19.42 | 75.78% |

![不同高度与后端沿程的 Z 误差](height_drift.png)

- **楼梯段**。0.50 m 前端一至二、二至三、三至四楼的 Z 误差分别为 2.08、2.07 和 13.83 cm。最后一段直接接 HBA，Z 误差降至 6.22 cm，横向 X 误差却从 7.74 增至 15.66 cm。串联 HBA 后分别为 8.78 和 16.86 cm。0.70 m 前端最后一段 Z 误差为 13.37 cm，直接 HBA 为 19.54 cm。八条轨迹均无位置误差超过 1 m 的帧。
- **闭合边**。RTAB-Map 两组各记录 78 条去重闭合边。按间隔严格超过 100 帧（10 s）筛选，0.50 m 有 4 条，0.70 m 有 2 条。核查两端真值后，均位于二楼 X 约 19 m 的回访走廊。三至四楼缺少这样的远时约束。日志中部分 ICP 和 RANSAC 匹配失败，两个后端仍输出了全部同戳位姿。闭合边条数不能代表独立回访次数。
- **三楼转角**。按真值选取世界坐标 (20.3, −7.0, 2.91) m 附近同一块楼板。0.50 m 组从上方观察的 629,923 个回波高度偏差中位数依次为 −4.37、−4.84、+3.82、+1.62 cm。0.70 m 组 496,295 个回波分别为 −5.13、−4.60、−9.02、−8.89 cm。两组在该窗口均无从下方观测的回波，不能计算楼板上下表面间距。

## 单图双向规划

[规划脚本](../../../experiments/forward_lidar/height_plan.py)对每张上楼图独立运行 PCT 和 A*。按首帧变换到世界系后统一减去旧 04 坐标原点 (−26, 6, 0.70) m。这个固定原点保留历史请求坐标。地面网格 10 cm，代价上限 20，端点 Z 容差 10 cm。机身半径 30 cm，要求侧向净余量 20 cm，检查离地 17～70 cm，并复核整段折线。仅在搜索结束后使用场景圆柱几何做检查。

[逐请求结果](height_paths.csv)包含 8 张估计图和 2 张真值参考图，每张各 11 个原请求 fixed 和 11 个历史诊断请求 near。下表只统计 fixed。室外出发共 4 个目标，另测相邻楼层双向 6 个请求以及四楼回室外 1 个请求。表中列出的相邻楼层均双向成功。

| 高度 | 处理 | 室外可达楼层 | 相邻楼层 | 通过数 | 四楼栅格相对请求 Z |
| --- | --- | --- | --- | ---: | ---: |
| 0.50 m | Point-LIO | 1、2、3 | 1↔2、2↔3 | 7/11 | −22.92 cm |
| 0.50 m | + RTAB-Map | 1、2、3 | 1↔2、2↔3 | 7/11 | −22.73 cm |
| 0.50 m | + HBA | 1 | 无 | 1/11 | −14.52 cm |
| 0.50 m | + RTAB-Map + HBA | 1 | 无 | 1/11 | −14.72 cm |
| 0.70 m | Point-LIO | 1 | 无 | 1/11 | −17.84 cm |
| 0.70 m | + RTAB-Map | 1 | 2↔3 | 3/11 | −17.45 cm |
| 0.70 m | + HBA | 1、2 | 1↔2 | 4/11 | −22.34 cm |
| 0.70 m | + RTAB-Map + HBA | 1、2 | 1↔2 | 4/11 | −21.36 cm |
| 两种高度分别测试 | 真值轨迹拼图 | 1、2、3、4 | 1↔2、2↔3、3↔4 | 各 11/11 | −3.00 cm |

0.50 m 纯前端由室外到三楼路径长 85.84 m，扣除机身半径后最小点云余量 20.44 cm，只比要求多 4.4 mm。RTAB-Map 对应 85.50 m、20.44 cm。这个结果对地图扰动敏感。仿真平台按真值控制采集，双向规划只读一张图。未验证独立下楼重定位、步态、机身俯仰碰撞或实机执行。

### 四楼失败的分解

1. **目标高度**。固定目标为 (36.05, −10.35, 3.78) m。0.50 m 纯前端最近地面 Z 为 3.551 m，其代价仅 3.89，因 Z 相差 22.92 cm 被拒。真值拼图同格为 3.750 m，所以前端与真值拼图在此相差 19.92 cm。表中相对请求的偏差包含了旧目标本身与真值拼图的差异。
2. **通道连通性**。仅在单独的诊断里，对缺失端点保持 XY 不动，改用同图最近的地面 Z（最大偏差 35 cm）。0.50 m 前端与 RTAB-Map 的三四楼仍双向无路。串联 HBA 的三四楼在诊断中双向通过，但一二楼、二三楼均不通。没有一张估计图从室外打通四楼。这个诊断不改变正式请求或约束。
3. **具体位置**。在 04 参考系沿三至四楼楼梯检查 X 距 47.8 m 不超过 1.1 m、Z 距楼梯参考斜面不超过 42 cm 的横截面。0.50 m 纯前端在 Y 约 −8.92 m 原有 11 列代价不超过 20，机身检查后为 0。Y 约 −5.12 m 处最低原始栅格代价已达 50，真值拼图为 12.62，机身检查后仍有 11 列可选。这里既有机身净空问题，也有代价过高的断面。
4. **真值对照**。用相同带噪扫描按各自真值位姿融合，保持 PCT、起终点和机身约束不变。0.50 m 与 0.70 m 从室外到四楼分别为 113.74 和 113.85 m，最小净余量 21.17 和 21.74 cm。两种采集高度都提供了足够的扫描信息。轨迹误差造成的地图变化足以使结果不同，尚不能把问题全部归结于单一方向的漂移。

## 复现和归档

在已有两个后端的开发容器中，从仓库根目录复用这次前端归档。以下以 0.50 m 为例，输出到新目录。0.70 m 切换到上列对应包名、批次和单独的新目录即可。若重录，使用[北线录制](../../../experiments/forward_lidar/record.py)与[核查](../../../experiments/forward_lidar/verify.py)，两者都传 `--pitch-deg 180 --height-m 0.50` 或 `--pitch-deg 180 --height-m 0.70`，上楼方向为 ascent，前端使用 `./navlab.sh mapping --bag "$name" --frontend pointlio --stride 1`。

```bash
name=building_full_north_inverted_h50cm_ascent_noisy
src=data/mapping/$name/20261230_110108_994445/frontend
out=data/north/inverted_height_repeat/h50
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
./navlab.sh backend "$src" --hba --output "$out/direct"
./navlab.sh backend "$src" --backend rtabmap --hba --output "$out/chain"
```

宿主机在同一仓库根目录使用已有 GPU、PCT 依赖和原北线网格。下列评分和规划目录应为首次创建。

```bash
name=building_full_north_inverted_h50cm_ascent_noisy
out=data/north/inverted_height_repeat/h50
py=data/navigation/20261230_pct/venv/bin/python
export OPENBLAS_NUM_THREADS=1 CUPY_CACHE_DIR="$PWD/data/navigation/20261230_pct/cupy_cache"
"$py" experiments/forward_lidar/height_eval.py "maps/$name/v001" "$out" reference
for stage in front back direct final; do
    "$py" experiments/forward_lidar/height_eval.py "maps/$name/v001" "$out" "$stage"
    "$py" experiments/forward_lidar/height_plan.py "maps/$name/v001" "$out" "$stage" \
        --sdf "$HOME/Datasets/Gazebo/models/legbot/BuildingFull/model.sdf"
done
```

本机本次数据根目录为 `data/north/inverted_height_v7/`。两组 direct 和 chain 子目录分别保留直接 HBA 和串联结果，chain 的 rtab.pcd 与 rtab.tum 为单独 RTAB-Map 阶段。每组 evaluation 下保留逐帧误差、参考点云与端点诊断，plan 下按阶段保留路径。truth_plan 使用相同的 evaluate_grid，直接从世界系 reference.pcd 减去 04 原点。辅助检查脚本 inspect_targets.py、probe.py、bands.py 和汇总脚本 summary.py 保存在本机数据根目录。

校验已通过历史 11,221 个文件、0.70 m 配置快照及 `h50/files.sha256` 所列 2,120 个新文件。默认无界面启动抽查 40 帧、781 条 IMU，仰角 −52°～+7°，平地 Z 约 −0.500 m。单独的静态启动检查结束时 Gazebo 进程退出超时，由 ROS launch 强制结束。正式录包已独立通过时序和地图校验。
