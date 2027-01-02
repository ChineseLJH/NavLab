# NavLab 系统架构

[文档首页](README.md) · [模块输入输出总表](module_io.md) · [建图实验](mapping_experiments.md) · [离线后端设计](backend_design.md)

NavLab 面向四足机器人导航。A、B、C 按使用场景划分。已有录包可从 B 开始，已建图可从 C 开始。仿真当前使用六自由度雷达载体，尚未验证足端接触、步态和实机通行能力。

## 三种工作模式

| 模式 | 目前能运行的流程 | 开发边界 |
| --- | --- | --- |
| A · 未知环境避障与采集 | Gazebo 场景 → [南线手动巡航或南北线自动预设（含补扫和逐层绕行）](reports/forward_lidar/README.md#录包命名) → 录包与时序检查 | 巡航使用仿真真值。自主探索、在线感知和局部避障待接入 |
| B · 离线建图 | 录包 → 前端拼图 → 按需优化和精化 → 版本化三维定位地图 | 地图包含点云、轨迹和元数据 |
| C · 已知环境导航 | 已有地图与前端观测 → [初始化和持续定位](localization_interfaces.md)。[单层规划实验](reports/navigation_04/README.md)可读入定位归档 | [三维通行性实验](reports/traversability_04/README.md)已在[北线 90° 竖装 0.70 m 上楼图](reports/forward_lidar/body.md)离线复核机身约束和跨层往返。[PCT 自动分层](reports/auto_floors/README.md)从点云独立提取楼层并做双向搜索。[室外平地闭环实验](reports/avoidance/README.md)可根据新障碍改道，[闭环入口](workflows.md#闭环导航实验)默认使用 Nav2 路径平滑与 MPPI 全向控制。[室外到四楼](reports/tower/README.md)已用自由载体在线跟踪固定 PCT 路径。[新对照](reports/search/README.md)在室外改用 A*，跨层按路段接入平滑与 MPPI。室外也可按实时阻挡切换[两条归档参考线](reports/search/paired.md)。正式导航与步态待接入。跟踪丢失后自动寻回暂缓 |

**A · 先到点，再探索**　后续计划先在无先验地图的环境中实现相对目标避障，再由探索模块自主选择下一个目标。两种任务都可为 B 采集数据。

**B · 从数据到地图**　可直接使用已有 rosbag。先比较各前端的轨迹、降采样累计地图和运行开销，再按需对入选方案做回环与全局优化，导出供 C 加载的地图。开发容器运行时，在工作区根目录执行 `./navlab.sh` 进入[建图菜单](../src/navlab_bringup/README.md)，在「建图」选择离线建图、实时建图或归档重新优化。

**C · 先定位，再导航**　默认用 3D-BBS 搜索机体初值，或指定初始 `map → odom`，使用 GICP、VGICP 或 NDT-OMP 持续定位。后续计划在定位可信后沿全局路径导航，复用 A 的实时避障能力。

## 数据流

实线表示已运行过的接口或独立实验。虚线表示待接入的在线链路。单层 Nav2 实验只检查路径，没有控制输出。

```mermaid
flowchart TD
    scene["Legbot 场景准备与校验"] --> raw
    presets["录包预设或手动默认配置"] -->|航点、角度、高度| raw
    raw["Gazebo 雷达，手动默认倒装 0.50 m"] -->|原生点云| sensor["转轴到 lidar_link"]
    imu["载体系带噪声 IMU"] -->|实时| input
    imu -->|录制| bag
    sensor -->|实时| input["输入适配"]
    sensor -->|录制| bag[("原始 rosbag")]
    demo["快速开始 · 合成点云、IMU 和真值"] -->|写入两份 MCAP| bag
    bag -->|回放| input
    input --> odom["局部里程计"]
    odom -.-> local["在线感知与滚动局部地图"]
    goal["相对目标或探索目标"] -.-> control
    local -.-> control["局部规划与运动控制"]
    loc -->|定位与状态| trial["室外 A* 重规划 · 平滑复核 · MPPI"]
    sensor -->|同戳点云| trial
    maps -->|04 单层栅格| trial
    trial -->|带戳速度| platform
    platform -->|反馈| trial
    control -.->|待接入| platform["Gazebo 下位机接口 · 平面控制"]
    test["仿真测试脚本"] -->|带戳速度| platform
    platform -->|执行速度与状态| test
    platform -->|施加速度| raw
    odom --> basic["轨迹与累计点云"]
    basic -->|补扫归档| near["离线机腹间隙观测"]
    near --> check["同戳几何评分"]
    ref --> rigid["前缘雷达与躯干离线扫掠"]
    basic -->|两次上楼归档| rigid
    ref["真值与楼体网格"] --> check
    basic -->|LIO 逐帧归档| backend["可选的全局优化"]
    bag -->|GLIM 或 KISS-SLAM 原生流程| backend
    basic --> export["三维定位地图导出"]
    basic -->|LIO 逐帧归档| fusion["多帧融合，可选近距过滤"]
    fusion --> export
    backend --> export
    export --> maps[("版本化地图")]
    maps -->|04 室外裁剪或完整点云| ground["地面分割离线实验"]
    odom -->|03 单帧归档或 04 同戳轨迹| ground
    bag -->|04 逐帧分割或重建入图帧索引| ground
    ground --> assess["候选掩码评估"]
    maps -->|04 完整 XYZ| labels["地面标签校验"]
    ground -->|同序掩码| labels
    maps --> init["3D-BBS 全图搜索"]
    odom -->|重力方向与单帧| init
    manual["可选初始 map → odom"] --> loc
    init -->|候选位姿| loc["先验地图定位"]
    maps -->|三维定位地图| loc
    odom -->|同戳位姿和机体系扫描| loc
    maps -.->|规划中的分层导航地图| planner["全局路径规划"]
    maps -->|04 完整 XYZ| trav["离线 PCT 或 DFKI 可通行图"]
    maps --> floors["PCT 离线自动分层"]
    fusion --> floors
    floors -->|固定上行路径| tower["跨层在线跟踪"]
    floors -->|PCT 栅格和地面高度| stages["按高度分段投影与平滑复核"]
    stages -->|复核参考线与路段代价图| mppi["跨层平面控制 · 默认 MPPI"]
    odom -->|同戳里程计差分| mppi
    loc -->|地图系位姿| mppi
    mppi -->|平面速度| tower
    loc -->|位姿与诊断| tower
    tower -->|含升降速度，direct 模式| raw
    floors -->|自动选点与双向搜索| traces
    trav -->|三维起终点搜索| traces["离线路径与断点复核"]
    maps -->|北线各安装角单图与同系 PCT 栅格| body["机身硬约束"]
    body -->|单图双向搜索| traces
    maps -->|04 点云投影| study["C4 单层 Nav2 独立实验"]
    loc -->|03 离线定位归档| study
    target["地图系目标点"] --> study
    study --> result["路径核验与绘图"]
    target -.-> planner
    loc -.-> planner
    planner -.-> control
```

## 模块职责

具体数据来源、必需输入、输出与消费者见[模块输入输出总表](module_io.md)。

NavLab 复用开源算法，负责传感器适配、坐标系约定、模块组合和数据管理。下表包含规划中的职责，`navlab_description` 和 [navlab_navigation](../src/navlab_navigation/README.md) 仍预留。[独立实验](../experiments/README.md)负责生成地面标签和复核结果。[navlab_perception](../src/navlab_perception/README.md) 仅提供离线地面标签校验。可通行性评估目前仅供离线实验。[机身几何约定](body_geometry.md)区分平地半径、跨层圆柱、前缘雷达有向盒实验和待标定的实机外形。

| `src/` 下的目录 | 职责 | 使用场景 |
| --- | --- | --- |
| [navlab_simulation](../src/navlab_simulation/README.md) | Gazebo 场景、传感器、ROS 2 桥接、采集轨迹、评估真值和[下位机运动接口](platform_interface.md) | 仿真与录包 |
| [navlab_bringup](../src/navlab_bringup/README.md) | 选择数据源、算法和地图，组合启动节点并配置话题映射 | A/B/C，定位可由根菜单第 5 项启动 |
| `navlab_description` | 机器人几何、传感器安装外参、静态 TF | A/B/C |
| [navlab_localization](../src/navlab_localization/README.md) | 统一里程计输出，提供全图搜索、精配准和持续定位 | 里程计用于 A/B/C，全局定位用于 C |
| [navlab_perception](../src/navlab_perception/README.md) | 地面标签校验，规划中的在线感知与可通行性评估 | A/C |
| [navlab_mapping](../src/navlab_mapping/README.md) | 维护滚动局部地图，组织离线优化、全局拼图与地图转换 | 局部地图用于 A/C，离线建图用于 B |
| [navlab_navigation](../src/navlab_navigation/README.md) | 规划中的代价地图、全局规划、局部避障、路径跟踪与平台速度适配 | A/C |
| [navlab_evaluation](../src/navlab_evaluation/README.md) | 统一轨迹、地图和性能评估 | 跨模块 |
| [navlab_interfaces](../src/navlab_interfaces/README.md) | 仅在标准 ROS 2 接口无法表达数据时定义消息、服务或动作 | 按需 |
| [third_party](../src/third_party/README.md) | 管理上游算法、驱动与源码版本 | 按需 |

## 模块如何协作

- **传感器与里程计**　前端可使用纯激光里程计或激光惯性里程计。下游使用统一的机体位姿和单帧点云，根据消息时间戳配对。传感器外参、时间基准和运动补偿方式随数据来源记录。
- **建图与存储**　默认保存估计轨迹和降采样点云地图。需要重做优化时可保留关键帧或录制前端输出。完整 SLAM 框架可以保留原生处理流程，通过文件与评估和地图导出模块交接。
- **地图与导航**　三维定位地图与分层导航地图共享全局参考系。地图版本应记录数据来源、原点和楼层关系。跨层规划还需要楼层连接信息和经过验证的通行能力。
- **运动执行**　默认巡航控制六自由度载体。可单独切换为平台模式，由接口测试端或独立避障实验发送机体系平面速度，Gazebo 插件限速、处理超时并回传施加速度和状态。两种控制源互斥。
- **仿真与评估**　仿真真值供采集脚本和独立评估使用。里程计、建图和导航只使用传感器与估计结果，回放时隔离真值变换和控制指令。

## 坐标系与时间

```text
map → odom → base_link → 传感器坐标系
```

里程计负责连续的 `odom → base_link`，机器人描述提供传感器外参。需要全局修正时，由建图后端或全局定位模块中的一方发布 `map → odom`。仅做局部估计和基础拼图时可以直接使用 `odom`。仿真与回放使用统一时钟。

## 本地数据

工作区的 `bags/` 保存录制数据，`data/` 保存运行结果，`maps/<名称>/vNNN/` 保存独立的[三维定位地图版本](../src/navlab_mapping/README.md#三维定位地图库)。正式地图尚未包含楼层关系与导航栅格。C4 的实验栅格与 PCT 分层结果可单独保存在 `data/navigation/`。三个目录均由 Git 忽略。
