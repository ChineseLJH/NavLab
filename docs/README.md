# NavLab 文档

[项目首页](../README.md) · [操作手册](workflows.md) · [接口总表](module_io.md) · [实验报告](reports/README.md)

第一次使用先看[开发容器和源码准备](../README.md#1-准备开发容器和源码)。已有数据时，从下面对应的一行开始。

## 按任务查找

| 现有输入 | 要做的事 | 得到的结果 |
| --- | --- | --- |
| Gazebo 场景和航点 | [录制并检查数据](workflows.md#采集录包) | 带时钟、点云、IMU 和真值的 MCAP |
| 原始录包 | [离线建图](workflows.md#离线建图) 或 [实时回放](workflows.md#实时建图) | 点云、轨迹和本次运行记录 |
| 保存过逐帧点云的前端归档 | [重跑后端](workflows.md#重新优化) | 新的优化结果，保留原归档 |
| 已选定的建图结果 | [导出并校验地图](workflows.md#地图管理) | 可独立加载的三维定位地图版本 |
| 正式地图和另一份前端归档 | [离线定位复测](workflows.md#离线复测) | 配准记录、修正轨迹和误差统计 |
| 正式地图和运行中的前端 | [在线定位](workflows.md#在线定位) | 地图系位姿、TF 和诊断 |
| 完整地图和同序地面标签 | [离线分析地形](../src/navlab_perception/README.md#离线运行) | 多层高程、坡度、高差和楼梯候选 |
| 04 地图和目标点 | [单层 Nav2 路径实验](reports/navigation_04/README.md#数据流和复现) | 路径与净空复核，无速度输出 |

**当前边界**　根菜单可完成采集、建图、批量评估、地图管理和定位。感知包使用独立离线命令。单层规划仍是独立实验，在线避障、闭环跟踪和跨层通行尚未接入。

## 开发与排错

| 想了解什么 | 从哪里看 |
| --- | --- |
| 各模块怎样协作 | [系统架构和工作模式](architecture.md) · [数据来源、输出与失败行为](module_io.md) · [规划中的接口](module_io.md#规划中的模块) |
| 容器、ROS 域、测试和数据位置 | [开发环境与测试](workflows.md#开发环境与测试) · [目录用途](workflows.md#结果放在哪里) · [常见问题](workflows.md#常见问题) |
| 上游依赖和传感器 | [源码版本与恢复](../src/third_party/README.md) · [仿真配置](../src/navlab_simulation/README.md) · [场景与采集笔记](simulation_notes.md) |
| 地图格式与算法选项 | [前端适配](../src/navlab_localization/README.md#局部里程计) · [后端设计](backend_design.md) · [定位地图格式](../src/navlab_mapping/README.md#三维定位地图库) |
| 坐标系、时间戳和 QoS | [定位接口](localization_interfaces.md) · [共享消息约定](../src/navlab_interfaces/README.md) |
| 地形与导航 | [地面标签](../src/navlab_perception/README.md#地面分割接口) · [地形字段](../src/navlab_perception/README.md#地形算法与输出) · [导航模块边界](../src/navlab_navigation/README.md) |
| 比较方法与历史数据 | [评估口径](../src/navlab_evaluation/README.md) · [前端回放与调参](mapping_experiments.md) · [实验代码](../experiments/README.md) · [报告索引](reports/README.md) |

## 维护约定

- 新增文件先看[目录与命名约定](development.md)，其中列出实验编号、楼层图、测试和 ROS 2 启动文件的命名示例。
- 启动命令和菜单操作集中在[操作手册](workflows.md)。包内 README 说明该模块的输入、输出、参数和限制。
- 模块边界变化时按[更新清单](module_io.md#更新清单)同步接口、架构和测试。在仓库根运行 `python3 -m unittest discover -s src/navlab_bringup/test -p test_module_io.py`，完整单元测试用 `./navlab.sh test`。
- 独立实验代码和配置放在 [experiments/](../experiments/README.md)。新测量在 [reports/](reports/README.md) 另记版本、输入、参数、结果与适用范围，保留原始测量。
