# NavLab · 三维激光雷达仿真、建图与导航

NavLab 面向四足机器人，将环境感知、离线建图和自主导航分开组织。仿真与实机共用传感器和里程计接口，具体雷达型号、扫描方式及消息格式由接入层处理。

**当前状态**　已提供 [Gazebo 仿真与数据采集](src/navlab_simulation/README.md)、[建图入口](src/navlab_bringup/README.md)、KISS-ICP、FAST-LIO2、Point-LIO 与 DLIO 基础拼图、[逐帧性能统计和轨迹评估](src/navlab_evaluation/README.md)。[开发镜像](.devcontainer/Dockerfile)默认准备 [GLIM GPU 里程计](src/navlab_localization/README.md#glim-gpu-里程计)所需的独立依赖。[离线后端](docs/backend_design.md)支持 RTAB-Map、原生 GLIM GPU 建图及可选 HBA 精化，KISS-SLAM 支持本地源码构建和原生运行。通过[批量入口](docs/backend_design.md#一次运行五条路线)可运行五条路线并生成报告。导航尚待接入。[五组后端实验的上游源码](src/third_party/README.md#建图后端依赖)已纳入版本清单，编译与运行兼容性需要分别验证。

## 三种工作模式

| 模式 | 运行位置 | 数据流 |
| --- | --- | --- |
| A · 未知环境避障与采集 | 仿真主机或机载计算机 | 相对目标 → 局部规划与实时避障 → 到达目标，按需录制原始数据 |
| B · 离线建图 | 工作站 | 原始数据 → 轨迹估计与点云拼接 → 按需优化并导出地图 |
| C · 已知环境导航 | 仿真主机或机载计算机 | 已有地图与实时观测 → 确定初始位姿 → 全局规划、跟踪与局部避障 |

**A · 先到点，再探索**　没有先验地图时，先让机器人绕开障碍，到达相对出发位置和朝向给定的目标。后续由探索模块自主选择下一个目标，复用到点导航能力。两种任务都可为 B 采集数据。

**B · 从数据到地图**　可直接使用已有 rosbag。先比较各前端的轨迹、降采样累计地图和运行开销，再按需对入选方案做回环与全局优化，导出供 C 加载的地图。开发容器运行时，在工作区根目录执行 `./navlab.sh` 进入[建图菜单](src/navlab_bringup/README.md)，选择 rosbag 后默认离线处理，也可切换实时回放。

**C · 先定位，再导航**　在已建图的室内外环境中，支持给定初始位姿或从任意位置启动。起点未知时，先在全图中匹配。若多个位置相似，可在局部避障保护下短距离移动，收集更多观测。定位可信后再沿全局路径导航，复用 A 的实时避障能力。定位丢失时暂停任务并重新定位。

```mermaid
flowchart TD
    sensor["仿真或实机传感器"] -->|实时| input["输入适配"]
    sensor -->|录制| bag[("原始 rosbag")]
    bag -->|回放| input
    input --> odom["局部里程计"]
    odom --> local["环境感知与滚动局部地图"]
    goal["相对目标或探索目标"] --> control
    local --> control["局部规划与运动控制"]
    odom --> basic["轨迹与累计点云"]
    odom -->|直连或回放| backend["可选的全局优化"]
    basic --> export["地图导出与转换"]
    backend --> export
    export --> maps[("版本化地图")]
    input --> loc
    maps --> loc["全局定位"]
    odom --> loc
    maps --> planner["全局路径规划"]
    loc --> planner
    planner --> control
```

## 模块职责

优先复用开源算法。NavLab 负责传感器适配、坐标系约定、模块组合、数据管理，以及四足机器人需要的地形分析。

| `src/` 下的目录 | 职责 | 使用场景 |
| --- | --- | --- |
| [navlab_simulation](src/navlab_simulation/README.md) | Gazebo 场景、传感器、ROS 2 桥接、采集轨迹和评估真值 | 仿真与录包 |
| [navlab_bringup](src/navlab_bringup/README.md) | 选择数据源、算法和地图，组合启动节点并配置话题映射 | A/B/C |
| `navlab_description` | 机器人几何、传感器安装外参、静态 TF | A/B/C |
| [navlab_localization](src/navlab_localization/README.md) | 统一里程计输出，提供历史地图匹配和重定位 | 里程计用于 A/B/C，全局定位用于 C |
| `navlab_perception` | 点云滤波、地面分割、障碍物提取、地形分析 | A/C |
| [navlab_mapping](src/navlab_mapping/README.md) | 维护滚动局部地图，组织离线优化、全局拼图与地图转换 | 局部地图用于 A/C，离线建图用于 B |
| `navlab_navigation` | 代价地图、全局规划、局部避障、路径跟踪与平台速度适配 | A/C |
| [navlab_evaluation](src/navlab_evaluation/README.md) | 统一轨迹、地图和性能评估 | 跨模块 |
| [navlab_interfaces](src/navlab_interfaces/README.md) | 仅在标准 ROS 2 接口无法表达数据时定义消息、服务或动作 | 按需 |
| [third_party](src/third_party/README.md) | 管理上游算法、驱动与源码版本 | 按需 |

## 模块如何协作

- **传感器与里程计**　前端可使用纯激光里程计或激光惯性里程计。下游使用统一的机体位姿和单帧点云，根据消息时间戳配对。传感器外参、时间基准和运动补偿方式随数据来源记录。
- **建图与存储**　默认保存估计轨迹和降采样点云地图。需要重做优化时可保留关键帧或录制前端输出。完整 SLAM 框架可以保留原生处理流程，通过文件与评估和地图导出模块交接。
- **地图与导航**　三维定位地图与分层导航地图共享全局参考系。地图版本应记录数据来源、原点和楼层关系。跨层规划还需要楼层连接信息和经过验证的通行能力。
- **仿真与评估**　仿真真值供采集脚本和独立评估使用。里程计、建图和导航只使用传感器与估计结果，回放时隔离真值变换和控制指令。

## 坐标系与时间

```text
map → odom → base_link → 传感器坐标系
```

里程计负责连续的 `odom → base_link`，机器人描述提供传感器外参。需要全局修正时，由建图后端或全局定位模块中的一方发布 `map → odom`。仅做局部估计和基础拼图时可以直接使用 `odom`。仿真与回放使用统一时钟。

## 目录与文档

工作区的 `bags/` 保存录制数据，`data/` 保存运行结果，`maps/` 保存供定位与导航加载的地图。三个目录均由 Git 忽略。

- [仿真模块与启动方式](src/navlab_simulation/README.md)
- [Gazebo 场景与采集笔记](docs/simulation_notes.md)
- [前端测试、录包方法与调参指南](docs/mapping_experiments.md)
- [后端测试报告 · 五条路线与 18 组结果](docs/reports/backend-04/README.md) · [首次横评](docs/reports/backend-04/index.html) · [统一入口复测](docs/reports/backend-04/source-run/index.html)
