# NavLab 文档

[项目首页](../README.zh-CN.md) · [English guides](en/README.md) · [操作手册](workflows.md) · [接口总表](module_io.md) · [实验报告](reports/README.md)

第一次使用先看[开发容器和源码准备](../README.zh-CN.md#1-准备开发容器和源码)。已有数据时，从下面对应的一行开始。

## 按任务查找

| 现有输入 | 要做的事 | 得到的结果 |
| --- | --- | --- |
| 初次复现建筑实验 | [准备场景、自动录包并建图](recording.md) · [场景与算法来源](../README.zh-CN.md#致谢与来源) | 五个模型文件、带噪声录包、核验结果和地图 |
| 报告中的北线、南线、安装角或旧包编号 | [查找对应的 rosbag 和录制参数](reports/forward_lidar/README.md#录包命名) | 菜单包名、路线、方向、高度及 IMU |
| Gazebo 场景和上位机速度指令 | [下位机运动接口](platform_interface.md) · [仿真验收](reports/platform.md) | 执行速度、指令状态和停车测量 |
| Gazebo 场景和航点 | [录制并检查数据](workflows.md#采集录包) | 带时钟、点云、IMU 和真值的 MCAP |
| 原始录包 | [离线建图](workflows.md#离线建图) 或 [实时回放](workflows.md#实时建图) | 点云、轨迹和本次运行记录 |
| 保存过逐帧点云的前端归档 | [重新融合](workflows.md#点云融合)或[重跑后端](workflows.md#重新优化) | 新的阶段结果，保留原归档 |
| 机身多大，楼梯盲区怎样核验 | [碰撞体与楼梯验证约定](body_geometry.md) · [逐帧对照](reports/stair_body/README.md#v3-独立上楼录包) | 本体、保护半径、采集与规划坐标、独立复核 |
| 楼梯点云出现双层或缺测 | [选择融合方式](workflows.md#点云融合) · [区分踏面和板底](reports/forward_lidar/fusion.md) | 不改变轨迹的对照地图与采样核查方法 |
| 已选定的建图结果 | [导出并校验地图](workflows.md#地图管理) | 可独立加载的三维定位地图版本 |
| 正式地图和另一份前端归档 | [离线定位复测](workflows.md#离线复测) | 配准记录、修正轨迹和误差统计 |
| 正式地图和运行中的前端 | [在线定位](workflows.md#在线定位) | 地图系位姿、TF 和诊断 |
| 完整地图和分割归档 | [校验地面标签](../src/navlab_perception/README.md#读取地面标签) | 原始 XYZ、同序标签和来源摘要 |
| 04 地图和 Gazebo | [平地闭环避障](reports/avoidance/README.md) | 无箱对照、临时加箱和实测轨迹 |
| 默认闭环控制 | [启动与评分](workflows.md#闭环导航实验) · [默认配置复测](reports/search/defaults.md) | 室外与跨层的平滑复核、MPPI 和前视对照入口 |
| 实验控制器 | [Gazebo 平滑与 MPPI 对照](reports/mppi/README.md) | 五组加箱实测、旋转惩罚复测与运行命令 |
| 04 地图和目标点 | [单层 Nav2 路径实验](reports/navigation_04/README.md#数据流和复现) | 路径与净空复核，无速度输出 |
| 三维定位地图或融合 PCD | [PCT 自动分层](workflows.md#pct-自动分层) · [结果与已知缺陷](reports/auto_floors/README.md#已知缺陷) | 楼层截面、自动测试点与跨层双向查询结果 |

**当前边界**　根菜单可完成采集、建图、批量评估、地图管理和定位。地面分割独立实验不参与导航。平地闭环避障和[室外到四楼固定路径在线跟踪](reports/tower/README.md)由独立脚本运行，正式导航节点与爬楼步态尚未接入。

## 开发与排错

| 想了解什么 | 从哪里看 |
| --- | --- |
| 各模块怎样协作 | [系统架构和工作模式](architecture.md) · [数据来源、输出与失败行为](module_io.md) · [规划中的接口](module_io.md#规划中的模块) |
| 容器、ROS 域、测试和数据位置 | [开发环境与测试](workflows.md#开发环境与测试) · [目录用途](workflows.md#结果放在哪里) · [常见问题](workflows.md#常见问题) |
| 上游依赖和传感器 | [源码版本与恢复](../src/third_party/README.md) · [仿真配置](../src/navlab_simulation/README.md) · [场景与采集笔记](simulation_notes.md) |
| 地图格式与算法选项 | [前端适配](../src/navlab_localization/README.md#局部里程计) · [后端设计](backend_design.md) · [定位地图格式](../src/navlab_mapping/README.md#三维定位地图库) |
| 坐标系、时间戳和 QoS | [定位接口](localization_interfaces.md) · [共享消息约定](../src/navlab_interfaces/README.md) |
| 感知与导航 | [地面标签](../src/navlab_perception/README.md#地面分割接口) · [可通行性算法选型](traversability.md) · [导航模块边界](../src/navlab_navigation/README.md) |
| 比较方法与历史数据 | [评估口径](../src/navlab_evaluation/README.md) · [前端回放与调参](mapping_experiments.md) · [实验代码](../experiments/README.md) · [报告索引](reports/README.md) |

## 维护约定

- 根目录的[英文首页](../README.md)和[中文首页](../README.zh-CN.md)共用实验报告和数据。更新项目进度、快速开始命令或实验指标时同步两版。中文文档引用首页章节时链接到中文版。
- 提交双语文档前，逐张预览插图和流程图，核对标题、图例、坐标轴、注释和替代文本的语言。含中文标注的图表用同一份数据另绘英文版，文件名加 `_en`，其余图片可以共用。
- 新增文件先看[目录与命名约定](development.md)，其中列出实验编号、楼层图、测试和 ROS 2 启动文件的命名示例。
- 英文导读和复现步骤放在 [docs/en/](en/README.md)，共用原报告的 CSV、JSON 和图片。英文[交互报告](en/benchmark.html)对应 04 后端复测的固定快照，保留原始数值和切片。
- 启动命令和菜单操作集中在[操作手册](workflows.md)。包内 README 说明该模块的输入、输出、参数和限制。
- 模块边界变化时按[更新清单](module_io.md#更新清单)同步接口、架构和测试。在仓库根运行 `python3 -m unittest discover -s src/navlab_bringup/test -p test_module_io.py`，完整单元测试用 `./navlab.sh test`。
- 独立实验代码和配置放在 [experiments/](../experiments/README.md)。新测量在 [reports/](reports/README.md) 另记版本、输入、参数、结果与适用范围，保留原始测量。
