# 竖装向前的 Point-LIO 后端复核

[录包参数](README.md#北线录包与参数) · 北线上楼，90° 竖装向前，0.70 m，带噪声 IMU。[自动录制](../../recording.md)用 `./navlab.sh record-preset north_forward_up`。

[采集记录](README.md) · [单图硬约束](body.md) · [全帧指标](backend_v4.csv)

2026-12-30 · v4 · NavLab `ee3ba57` 加北线实验脚本 · [项目后端配置](../../backend_design.md)。只用 `building_full_north_vertical_forward_ascent_noisy` 的同一份 Point-LIO 前端归档。保留原地图和已有规划结果，不将优化图导入正式地图库。

## 全帧对照

2,369 个同戳机体系点云，间隔 0.1 s，包含起步前约 30 s 静止。RTAB-Map 使用[当前 ICP 和空间邻近配置](../../../src/navlab_mapping/config/rtab.json)，HBA 直接接前端，两层、两线程。两项独立运行。[评估](../../../src/navlab_evaluation/navlab_evaluation/benchmark.py)按每条轨迹首个共同位姿对齐，只在算法完成后用真值打分。用同帧扫描按真值重建 5 cm 体素参考图，地图 F1 统计双向 10 cm 内近邻的吻合程度，不能替代独立定位或通行验证。

| 输入 | 全程位置 RMSE cm | 峰值 cm | 终点 cm | 二至三楼横向 RMSE cm | 三至四楼位置 RMSE cm | 地图 F1 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Point-LIO | 46.32 | 84.94 | 22.44 | 61.02 | 65.48 | 79.73% |
| 加 RTAB-Map | 42.27 | 83.65 | 24.50 | 51.78 | 50.24 | 80.72% |
| 直接接 HBA | 42.33 | 287.14 | 48.27 | 46.13 | 81.70 | 76.80% |

二楼走廊 95.3 至 96.3 s 沿建筑 +X 前进 1.200 m，Point-LIO 估计 1.597 m，RTAB-Map 估计 1.597 m，直接接 HBA 估计 1.547 m。二至三楼沿用[前次取段规则](body.md#数据与漂移)。三至四楼用同一窗口，将首级参考 Y、Z 改为 −3.08 和 3.07 m。

- **HBA** 的平均位置误差有所下降，局部出现明显跳变。三至四楼 190.6 至 190.7 s 真值位移 0.119 m，前端位移 0.146 m，HBA 位移 2.819 m。已核对原始 pose.json、纳秒索引和导出的 optimized.tum。HBA 全程 22 帧位置误差超过 1 m。该段结果不能直接替换原图。
- **RTAB-Map** 有 377 条去重闭合边，其中 290 条的两端都位于最初 300 帧静止段。闭合边数不能当成有效重访次数。二楼直廊这一秒仍多估约 39.7 cm。

## 每十帧取一帧

同一前端归档按每秒一帧取 237 个时间戳。组内前端、RTAB-Map、RTAB-Map 再接 HBA 的位置 RMSE 依次为 46.23、46.23、50.49 cm，地图 F1 依次为 77.89%、77.85%、67.20%。21 条闭合边全部在最初 31 个采样位姿间。最后一级的最大位置误差为 2.02 m，仍在三至四楼，发生在 191.7 s。采样率和 HBA 的输入轨迹均有变化，不能把与全帧组的差异单独归因于抽帧。

## 复现

使用已准备好两个后端的开发容器，在工作区根目录执行。全帧两项输出在本机 `data/north/backend_v4/{rtabmap,hba}/` 的独立时间戳目录，评估中间文件在 `evaluation/`，抽帧对照保存在原数据集目录的 `20261230_100147_742948/`。下例使用新目录。

```bash
src=data/mapping/building_full_north_vertical_forward_ascent_noisy/20261230_090815_119461/frontend
out=data/north/backend_v4_repeat
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
./navlab.sh backend "$src" --backend rtabmap --output "$out/rtabmap"
./navlab.sh backend "$src" --hba --output "$out/hba"
./navlab.sh mapping --archive "$src" --backend rtabmap --refine hba --stride 10
```

对全帧结果核对 timestamps_ns.txt 与前端时间序列一致。用 [rebuild](../../../src/navlab_mapping/navlab_mapping/offline.py) 按这组时间戳的真值位姿重建参考点云，再用 Evaluator.score 读取各自的轨迹和 map.pcd。全帧评估脚本保存在本机 `data/north/backend_v4/evaluate.py`。
