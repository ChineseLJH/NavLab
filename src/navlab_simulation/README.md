# navlab_simulation

本包提供 Gazebo 场景、雷达与 IMU 载体、ROS 2 话题桥接和航点巡航。它负责生成可重复采集的传感器数据，供里程计、建图和导航模块使用。

默认场景 `BuildingFull` 使用 [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) 的开源 Gazebo 仿真地图，包含室外障碍区、楼体与楼梯。详见[固定版本、文件来源及许可说明](../../docs/recording.md#开源仿真地图来源)。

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

Gazebo 向 ROS 2 提供点云 `/lidar/points`、惯性测量 `/lidar/imu` 和时钟 `/clock`，默认接收 `/cmd_vel`。控制平台时只启用一个速度指令来源。

[当前载体](models/lidar_platform/model.sdf)关闭了重力。雷达绕 +Y 轴倒装 180°，扫描原点在载体中心。[场景](worlds/building_full.sdf)起点与[默认南线上楼航线](config/waypoints.yaml)按平地离地 0.50 m 设置。楼梯段按航点插值，实际距离随踏面起伏。载体只有雷达外观，没有躯干碰撞体。[规划圆柱和离线前缘雷达盒体](../../docs/body_geometry.md)只参与几何计算，不会产生接触反力。

桥接先发布内部 `/forward/points`（`forward_sensor`），[转轴节点](scripts/lidar_mount.py)将 (x, y, z) 转为 (−x, y, −z)，在原时间戳发布 `/lidar/points`（`lidar_link`）。仿真 IMU 固定在载体系，前端继续使用单位外参，旧包不经过该节点。实机内置 IMU 随雷达翻转时应按标定外参处理。巡航脚本使用 `/ground_truth/odom` 跟踪航点，采集结果不能证明真实机器人的避障、碰撞处理或爬楼能力。

桥接的 `/tf` 包含仿真真值 `odom → lidar_link`。运行估计算法时应隔离这条变换，独立评估工具可读取真值轨迹。

## 启动

在宿主机仓库根目录执行 `./navlab.sh prepare-scene --download`。已有 Legbot 源码可用 `--source 仓库根目录`。进入开发容器执行 `./navlab.sh prepare-scene --check`，再用 `./navlab.sh record-preset south_short` 验证自动采集。见[模型目录、引用链和录包预设](../../docs/recording.md)。

手动启动时，在仓库的开发容器内构建仿真包。默认场景依赖宿主机 `~/Datasets/Gazebo/models/legbot/BuildingFull` 及其引用的模型资源，容器将数据集只读挂载到 `/datasets`。GPU 雷达需要可用的渲染环境。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/navlab_simulation
source install/setup.bash
ros2 launch navlab_simulation simulation.launch.py
```

默认打开完整建筑场景和 RViz，平台静止。可追加 `headless:=true rviz:=false` 无界面运行，或用 `follow:=true` 自动巡航。`waypoints:=/绝对路径/route.yaml` 可替换路线。修改脚本、插件或模型后重新构建。

## 下位机仿真

`./navlab.sh simulation control:=platform` 启用[平面控制接口 v1](../../docs/platform_interface.md)，与 `follow:=true` 互斥。运动插件仅接收 `/platform/cmd_vel`，回传 `/platform/applied_velocity` 与 `/platform/status`。查看[桥接配置](config/platform.yaml)和[自动验收](../../docs/reports/platform.md)。以下六自由度采集、录包命令沿用默认 `control:=direct`。

## 六自由度运动

[运动插件](src/motion_system.cpp)通过桥接接收 `/cmd_vel`（`geometry_msgs/Twist`），线速度与角速度都相对机体前、左、上三轴。插件从上一步实际施加的速度出发，在一个指令周期内线性插值，避免小幅降速时反复短刹和滑行。每个物理步使用当前姿态将目标转到世界系，按实际步长限制速度增量的模长，再转回机体系交给 Gazebo 积分。匀速转弯时，向心加速度也占用线加速度额度。速度与转弯半径要求冲突时，平台暂时无法同时跟上两者。加速度允许阶跃，不限制加加速度。

运动参数统一设在[模型文件](models/lidar_platform/model.sdf)的 `navlab::MotionSystem` 下。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `max_linear_speed` | 1.2 m/s | 三轴合速度上限 |
| `max_linear_acceleration` / `max_linear_deceleration` | 各 0.6 m/s² | 加速与制动时的速度增量上限除以步长 |
| `max_angular_speed` | 1.0 rad/s | 三轴合角速度上限，包含偏航 |
| `max_angular_acceleration` | 1.5 rad/s² | 三轴合角加速度上限 |
| `max_pitch_deg` | 20° | 正负俯仰边界，接近边界时提前制动 |
| `command_period` | 0.05 s | 巡航发送周期与插件目标插值时间 |
| `command_timeout` | 0.5 s | 仿真时间内未收到新指令时平滑减速至静止 |

俯仰限位为转动中的俯仰轴预留制动能力。配置需满足 `0 < θ < 90°` 且 `α_max > ω_max² / (2 cos θ)`，θ 为最大俯仰角。暂停时冻结运动和超时计时，恢复时使用最新指令。仿真重置会清除历史速度和指令。

[巡航控制器](scripts/follow_waypoints.py)以 20 Hz 跟踪三维航点，根据行进方向和坡度调整偏航与俯仰，在转弯时降低目标速度。根据剩余距离、制动能力和一个控制周期的行程提前减速。终点发零指令后，连续 5 帧真值线速度、角速度分别低于 0.001 m/s、0.001 rad/s 且位置在容差内才确认完成。旧路线的 `max_vel`、`max_yaw_rate`、`max_acc` 可降低巡航目标或提前制动，逐步限幅由插件执行。

## IMU 仿真

[IMU 插件](src/imu_system.cpp)根据载体在世界坐标系中的实际位置计算相邻 5 ms 区间的平均速度，再由速度变化估算三轴加速度。加速度和角速度转到 `lidar_link`，由 Gazebo ImuSensor 处理重力投影和噪声。输出仍为 200 Hz 的 `/lidar/imu`。消息头标记当前仿真采样时刻。两次位置差分的动态加速度约滞后 5 ms，重力投影和角速度使用当前姿态与运动状态。

- `imu_profile:=ideal` 仅用于显式选择的对照实验，保留运动加速度和重力，关闭噪声。
- `imu_profile:=noisy` 是仿真与建图启动入口的默认值，给六轴分别添加高斯白噪声。[模型参数](models/lidar_platform/model.sdf)参照 [Livox MID-360](https://www.livoxtech.com/cn/mid-360/specs) 所列 ICM40609，采用 [TDK ICM-40609-D 规格书](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000330_icm-40609-d_v1.2.pdf) 第 10–11 页的 100 Hz 带宽典型 RMS。加速度计为 0.00980665 m/s²，陀螺仪为 0.0007854 rad/s。整机滤波与零偏漂移未经标定，当前不额外注入零偏或随机游走。

在仿真 launch 命令后追加上述参数，或在工作区根目录运行 `./navlab.sh pointlio source:=sim follow:=true imu_profile:=noisy rviz:=true`。参数只对新仿真生效，旧录包保留原始测量。单独启动 Gazebo 时需将安装目录下两个插件所在的 `lib` 目录加入 `GZ_SIM_SYSTEM_PLUGIN_PATH`。

## 录制和检查

根菜单 `1 → 3` 和下方未指定航点文件的命令均走南线。北线可选菜单 **1 → 5**，或参考[独立采集脚本与录包参数表](../../docs/reports/forward_lidar/README.md#北线录包与参数)。独立北线采集和核查默认倒装，`--height-m 0.70` 复现原高度，`--pitch-deg` 选择安装角。见[高度对照](../../docs/reports/forward_lidar/height.md)。

开发容器内录制大点云时，可复用仓库已有的 [Fast DDS 配置](../navlab_bringup/config/fastdds.xml)。在启动仿真、录制与巡航的各终端先执行下列命令，每个参与者的共享内存段为 32 MiB。

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/src/navlab_bringup/config/fastdds.xml
```

仿真静止启动，保持 `follow:=false`。另开两个已加载工作区的容器终端，使用相同 ROS 域。先录制，等录制器收到 `/clock` 并订阅传感器后再启动巡航。输出路径需尚不存在。[录制 QoS](config/record_qos.yaml) 为时钟、IMU 和真值各保留约一秒的接收队列，减少录制大帧点云时的丢样风险。

```bash
# 录制终端
ros2 bag record --use-sim-time -s mcap -o bags/my_route \
  --qos-profile-overrides-path src/navlab_simulation/config/record_qos.yaml --topics \
  /clock /tf /ground_truth/odom /lidar/points /lidar/imu /cmd_vel

# 巡航终端
ros2 run navlab_simulation follow_waypoints --ros-args -p use_sim_time:=true
```

确认停车后保留几秒静止数据，在录制终端按 Ctrl+C，等待写盘结束。录包时间取自仿真时钟，传感器同步以消息头为准。跨话题到达顺序可能不同，离线读包仍需等待 IMU 覆盖扫描时刻。检查脚本按默认场景的 1 ms 物理步长核对时钟、10 Hz 点云、200 Hz IMU、50 Hz 真值的间隔和覆盖范围。

```bash
ros2 bag info bags/my_route
python3 src/navlab_simulation/test/check_bag.py bags/my_route
```

在已加载工作区的容器中运行 `ROS_DOMAIN_ID=181 python3 src/navlab_simulation/test/check_inverted.py`，会启动无界面 BuildingFull，核对 40 帧视场、地面高度和同戳带噪声 IMU，需要 GPU 和空闲 ROS 域。

以下两项测试自带无渲染空场景，使用默认运动参数和空闲 ROS 域。分别检查 IMU 两种配置，以及速度积分、转弯、俯仰、超时、暂停与重置。

```bash
ROS_DOMAIN_ID=186 python3 src/navlab_simulation/test/check_imu.py
ROS_DOMAIN_ID=186 python3 src/navlab_simulation/test/check_motion.py
```
