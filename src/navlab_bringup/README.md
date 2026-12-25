# navlab_bringup

本目录负责组合启动 NavLab 的各个模块，集中管理数据源、参数、话题映射和节点生命周期。当前已接入 KISS-ICP、FAST-LIO2、Point-LIO、DLIO 和[可选的 GLIM GPU 前端](../navlab_localization/README.md#glim-gpu-里程计)，其他组合仍为设计方向。

## 组合方式

| 使用场景 | 协调的模块 |
| --- | --- |
| 实时采集与避障 | 传感器、里程计、感知、局部规划和原始数据录制 |
| 离线建图 | 数据回放、里程计、点云拼接、可选的全局优化和地图导出 |
| 已知环境导航 | 地图加载、全局定位、实时感知、规划与控制 |

## 数据源切换

前端可读取实时传感器或原始数据包。通过 `archive_stride:=10` 可每十个配对保存一帧机体系点云，默认关闭。[离线后端](../../docs/backend_design.md)通过 `./navlab.sh backend` 单独启动，读取前端归档或原生系统数据。

启动时为每条输入选择一个来源，统一仿真或回放时钟，避免重复发布坐标变换和控制指令。结束回放后，等下游处理完积压数据再保存结果。数据格式转换由对应模块负责。

通过 `./navlab.sh benchmark bags/building_full_04` 启动[五路线批量评估](../../docs/backend_design.md#一次运行五条路线)，根据精确共同时间戳选择后端输入，自动生成报告。录制与回放示例见[离线建图实验](../../docs/mapping_experiments.md)。

## 建图入口与模式切换

开发容器 `lidar-simulation` 运行时，在宿主机工作区根目录执行 [`./navlab.sh`](../../navlab.sh)。[菜单](scripts/mapping_menu.py)中选择 **前端 → rosbag 建图 → 数据包 → 处理模式**。只有一个数据包时自动选中。回车默认离线，输入 `2` 切换到实时回放。Gazebo 直接使用实时传感器。

也可以直接传参，以下命令任选一条。

```bash
./navlab.sh fastlio2 source:=bag mode:=offline rviz:=true
./navlab.sh pointlio source:=bag mode:=offline rviz:=true
./navlab.sh dlio source:=bag bag:=bags/building_full_03 mode:=offline rviz:=true
./navlab.sh kiss_icp source:=bag mode:=offline rviz:=true
./navlab.sh kiss_icp source:=bag mode:=realtime rviz:=true
./navlab.sh kiss_icp source:=sim follow:=true rviz:=true
```

[公共启动文件](launch/mapping.launch.py)按顺序启动可选的 RViz 与轨迹显示、地图记录器、里程计和输入源。默认每步间隔 2 秒，`startup_delay:=0` 可关闭。使用 `./navlab.sh kiss_icp --show-args` 查看全部参数。默认 ROS 域为 168，可设置 `NAVLAB_DOMAIN_ID` 隔离不同任务。源码变更后可设置 `NAVLAB_REBUILD=1` 重新构建。

| 输入 | 运行方式 |
| --- | --- |
| `bag` + `offline` | [读包节点](scripts/bag_source.py)直接读取仿真 MCAP，最多允许 4 帧等待处理确认。按帧时间戳核对记录器的确认，全部完成后请求保存。 |
| `bag` + `realtime` | 同一节点按雷达时间戳差调度扫描，目标为原速。发帧时不等拼图确认，结束时核对实际配对数。过载可能造成延迟或缺帧。 |
| `sim` | 启动 [Gazebo](../navlab_simulation/README.md) 与桥接。默认静止，`follow:=true` 自动巡航，真值 TF 隔离到 `/ground_truth/tf`。 |

KISS-ICP 只需雷达数据，FAST-LIO2、Point-LIO、DLIO 和 GLIM 还要求同一时钟的 `/lidar/imu`。读包时按前端需求转发传感器消息，真值里程计仅供可视化与评估。按扫描时间发布 `/clock`，不回放控制指令或真值 TF。未指定 Fast DDS 配置时使用[建图进程专用配置](config/fastdds.xml)，每个参与者使用 32 MiB 共享内存段。

## 显示与保存

建图视图从仿真的 `lidar.rviz` 生成，视角固定在 `odom`。默认累积最近 5 秒的 `/lio/cloud_body`，红色为当前扫描，RGB 三轴标出估计位姿，绿色线为轨迹。默认启用 **Accumulated map**，运行中稀疏预览全程，读包正常结束后一次性显示完整降采样地图。勾选 **Ground Truth** 查看仿真轨迹。预览不参与拼图。

结果写入 `data/<前端>/<时间戳>/`。查看 `timing.csv` 的逐帧明细和 `performance.json` 的耗时分布。等待保存提示后可关闭 RViz。提前 Ctrl+C 会尽量保存已处理的部分，核对 `run.json` 中的状态和帧数。详情见[地图记录](../navlab_mapping/README.md)与[评估说明](../navlab_evaluation/README.md)。

## 重新查看结果

在工作区根目录运行 `./navlab.sh view`，RViz 会显示最近保存的 `map.pcd` 和同目录的 `frontend.tum` 轨迹。用 `./navlab.sh view data/fastlio2/<时间戳>` 指定某次运行。查看时只加载已有结果，使用独立话题，不启动里程计或回放数据。
