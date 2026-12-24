# navlab_simulation

本包提供 Gazebo 场景、雷达与 IMU 载体、ROS 2 话题桥接和航点巡航。它负责生成可重复采集的传感器数据，供里程计、建图和导航模块使用。

## 资源与入口

| 位置 | 用途 |
| --- | --- |
| [worlds/](worlds/) | 定义场景布局、物理系统与模型引用 |
| [models/](models/) | 定义载体、传感器和安装位置 |
| [config/bridge.yaml](config/bridge.yaml) | 配置 Gazebo 与 ROS 2 之间的消息类型和传输方向 |
| [config/waypoints.yaml](config/waypoints.yaml) 和 [巡航脚本](scripts/follow_waypoints.py) | 定义并跟踪数据采集路线 |
| [simulation.launch.py](launch/simulation.launch.py) | 启动 Gazebo、桥接及可选的 RViz 和巡航节点 |
| [rviz/](rviz/) | 提供点云、轨迹与坐标系的显示配置 |

## 数据与使用边界

Gazebo 向 ROS 2 提供点云 `/lidar/points`、惯性测量 `/lidar/imu` 和时钟 `/clock`，并接收 `/cmd_vel`。控制平台时只启用一个速度指令来源。

[当前载体](models/lidar_platform/model.sdf)关闭了重力，雷达和 IMU 共用 `lidar_link`。巡航脚本使用 `/ground_truth/odom` 跟踪航点，采集结果不能证明真实机器人的避障、碰撞处理或爬楼能力。

桥接的 `/tf` 包含仿真真值 `odom → lidar_link`。运行估计算法时应隔离这条变换，独立评估工具可读取真值轨迹。

## 启动

在仓库的开发容器内构建仿真包。默认场景依赖宿主机 `~/Datasets/Gazebo/models/legbot/BuildingFull` 及其引用的模型资源，容器将数据集只读挂载到 `/datasets`。GPU 雷达需要可用的渲染环境。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/navlab_simulation
source install/setup.bash
ros2 launch navlab_simulation simulation.launch.py
```

默认打开完整建筑场景和 RViz，平台静止。启动入口支持选择巡航路线、无界面运行及关闭 RViz。具体操作见[场景与采集笔记](../../docs/simulation_notes.md)。
