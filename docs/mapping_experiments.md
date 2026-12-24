# 离线建图实验与前端回放

在工作区根目录执行 `./navlab.sh`，可用原始包 `bags/building_full_01` 运行 E1 的 FAST-LIO2、E2 的 Point-LIO 或 E4 的 KISS-ICP 前端并导出轨迹和累计地图。下表为五组计划，每次只运行一组。其余前端和所有后端尚待接入。

| 实验 | 方案标识 | 前端 | 后端 | 运行方式 |
| --- | --- | --- | --- | --- |
| E1 | fastlio2 | [FAST-LIO2（Ericsii）](https://github.com/Ericsii/FAST_LIO_ROS2/tree/ros2) | 按需接入独立后端 | 前端独立运行，入选后可直连或回放 |
| E2 | pointlio | Point-LIO | 按需接入独立后端 | 前端独立运行，入选后可直连或回放 |
| E3 | dlio | DLIO | 按需接入独立后端 | 前端独立运行，入选后可直连或回放 |
| E4 | kiss_slam | KISS-ICP | KISS-SLAM 原生后端 | 原生离线运行，仅用激光 |
| E5 | glim | GLIM | GLIM 原生后端 | 原生离线运行，激光与 IMU |

## 第一轮：前端里程计与基础建图

用同一份原始包依次运行 FAST-LIO2、Point-LIO、DLIO 和 E4 的 KISS-ICP，使用 `frontend` 模式。每个前端都要生成地图。按[基础拼图约定](../src/navlab_mapping/README.md)统一体素边长，建议从 5 cm 开始，记录实际参数。默认保存前端轨迹、累计 PCD、配置、元数据和性能统计，不录完整前端包，不保存逐帧点云。

重新加载各组 PCD，在相同区域和视角检查墙壁重影、地面平整度及覆盖情况。结合[轨迹误差与资源开销](../src/navlab_evaluation/README.md)选出 1～2 个前端。若基础地图已满足使用要求，可直接开展定位与导航验证。

## 第二轮：按需优化与完整系统对比

从原始包重跑入选前端，接入独立后端做回环检测和全局优化。后端另行选型，位姿图优化（PGO）是候选方案之一。单次建图可直接连接。后端支持关键帧输入时可只保留关键帧和位姿。需要反复逐帧回放时再录前端包。将优化结果写入新目录，保留第一轮结果用于对照。HBA 仅作为后续可选精化。

E4 的 KISS-SLAM 和 E5 的 GLIM 分别以 `native` 模式处理同一份原始数据，保留原生后端，参加最终地图和系统性能比较。独立运行 KISS-ICP 只用于观察 E4 的前端表现。

## 启动与回放

拟由[启动模块](../src/navlab_bringup/README.md)协调以下四种运行方式。

| 模式 | 数据流 |
| --- | --- |
| `frontend` | 原始包 → 前端 → 估计轨迹与累计 PCD |
| `direct` | 原始包 → 前端 → 独立后端 |
| `backend` | 前端包 → 独立后端 |
| `native` | 原始包 → 完整 SLAM 框架 → 原生结果 |

只改后端参数时可重放同一份前端包。更改传感器外参、时间处理、前端参数或代码后应重新生成对应输入。

## 可选：手动录制与回放示例

以下是接入节点后使用的 ROS 2 命令。各终端加载相同的 Jazzy 工作区、使用同一独立 ROS 域，工作目录为 `/workspace`。停止在线仿真，所有算法节点启用 `use_sim_time`。示例以 E1 为例。

1. 启动[前端适配器](../src/navlab_localization/README.md)及外参。直连时同时启动 [后端](../src/navlab_mapping/README.md)。先启动录制器，确认订阅建立后再播放原始包。

   ```bash
   mkdir -p bags/frontend/building_full_01/fastlio2_v1
   ros2 bag record -o bags/frontend/building_full_01/fastlio2_v1/bag \
     /lio/odom /lio/cloud_body /clock
   ```

2. 另一终端回放原始包。仅播放已有时钟和传感器，隔离真值 TF、真值里程计与控制指令。

   ```bash
   ros2 bag play bags/building_full_01 --topics /clock /lidar/points /lidar/imu
   ```

3. 原始包结束后等前端处理完最后一帧，再用 Ctrl+C 结束录制。用 `ros2 bag info bags/frontend/building_full_01/fastlio2_v1/bag` 核对消息数并保存前端配置与外参。直连时等后端处理完再保存结果。
4. 单独重跑后端时，关闭前端、录制器和旧的后端实例。启动全新后端，确认订阅就绪后执行下列命令。

   ```bash
   ros2 bag play bags/frontend/building_full_01/fastlio2_v1/bag \
     --topics /clock /lio/odom /lio/cloud_body
   ```

5. 等后端排空队列、完成最终优化，调用保存服务。核对接收、配对、处理、丢弃计数后再评估。

两次回放都已有 `/clock`，不要追加 `--clock`。实机原始包若无时钟，首次回放时用 `--clock` 生成并录入前端包。录制时间只决定回放节奏，配对和轨迹导出使用消息头时间。

## 回放一致性验收

先用同一次直连录下前端包，再以相同参数重放给新启动的后端。逐项对比点云数、配对时间戳、关键帧时间戳、回环和最终轨迹。先定位漏帧或时间配对差异，再分析优化数值差异。回放结束本身不代表后端已经处理完毕。
