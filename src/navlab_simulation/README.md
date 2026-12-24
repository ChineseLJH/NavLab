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

## IMU 仿真

[IMU 插件](src/imu_system.cpp)根据载体在世界坐标系中的实际位置计算相邻 5 ms 区间的平均速度，再由速度变化估算三轴加速度。加速度和角速度转到 `lidar_link`，由 Gazebo ImuSensor 处理重力投影和噪声。输出仍为 200 Hz 的 `/lidar/imu`。位置差分使动态加速度约滞后一个采样周期，速度阶跃会产生短脉冲。

- `imu_profile:=ideal` 为默认值，保留运动加速度和重力，关闭噪声。
- `imu_profile:=mid360` 给六轴分别添加高斯白噪声。[模型参数](models/lidar_platform/model.sdf)参照 [Livox MID-360](https://www.livoxtech.com/cn/mid-360/specs) 所列 ICM40609，采用 [TDK ICM-40609-D 规格书](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000330_icm-40609-d_v1.2.pdf) 第 10–11 页的 100 Hz 带宽典型 RMS。加速度计为 0.00980665 m/s²，陀螺仪为 0.0007854 rad/s。整机滤波与零偏漂移未经标定，当前不额外注入零偏或随机游走。

在仿真 launch 命令后追加上述参数，或在工作区根目录运行 `./navlab.sh pointlio source:=sim follow:=true imu_profile:=mid360 rviz:=true`。参数只对新仿真生效，旧录包保留原始测量。单独启动 Gazebo 时需将安装目录下的 `libnavlab_imu.so` 所在目录加入 `GZ_SIM_SYSTEM_PLUGIN_PATH`。

[独立测试](test/check_imu.py)在空场景中验证采样间隔、静止噪声、加减速和转弯。请在加载工作区后使用空闲 ROS 域执行 `ROS_DOMAIN_ID=186 python3 src/navlab_simulation/test/check_imu.py`。
