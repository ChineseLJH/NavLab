# navlab_navigation

这里预留在线规划、局部避障和跟踪控制的工程实现。当前没有可启动的导航节点。已有的[单层规划实验](../../experiments/navigation/)在隔离的 ROS 域使用 Nav2 求解并检查路径，详见[实测结果](../../docs/reports/navigation_04/README.md)。

| 边界 | 当前可用范围 |
| --- | --- |
| [地图](../navlab_mapping/README.md) | 单层 Nav2 实验按固定高度带生成栅格。[PCT 自动分层](../../docs/reports/auto_floors/README.md)可独立读取地图或融合 PCD，估计各层高度并测试跨层路径。两者均不改写定位地图 |
| [定位](../navlab_localization/README.md) | 实验可以读取离线定位记录作为起点。尚未订阅在线定位状态 |
| [感知](../navlab_perception/README.md) | 地面候选只供离线复核。[多层可通行性实验](../../docs/reports/traversability_04/README.md)直接读取三维地图，[单图双向查询](../../docs/reports/forward_lidar/body.md)可检查机身范围，结果未接入 Nav2 |
| 控制 | 实验仅保存路径和测量结果。失败时无可执行路径，全程不发送速度 |

[下位机运动接口 v1](../../docs/platform_interface.md)已由独立测试脚本在 Gazebo 验收。[平地闭环实验](../../docs/reports/avoidance/README.md)已独立接收在线定位、同步点云和平台反馈，重规划并发送机体系速度。闭环脚本另提供[路径平滑和 MPPI 全向控制](../../docs/reports/mppi/README.md)，平台接口不变。上表仅描述静态实验。

计划中的接口见[模块输入输出总表](../../docs/module_io.md#规划中的模块)。[可通行性算法选型](../../docs/traversability.md)列出多层地图与局部感知的候选方案，尚未接入。
