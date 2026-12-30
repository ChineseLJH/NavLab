# Gazebo 场景与数据采集笔记

[文档首页](README.md) · [采集录包](workflows.md#采集录包) · [04 包采集条件](mapping_experiments.md#测试包如何采集) · [仿真模块](../src/navlab_simulation/README.md) · [开源仿真地图来源](recording.md#开源仿真地图来源) · [本地场景](#本地场景)

日常采集按操作手册运行。这里补充 Gazebo 场景资源、独立启动和 RViz 验收步骤。文末实验 01～04 是场景学习笔记，编号与 BuildingFull 的录包编号相互独立。

## 快速复现实验

先按[模型安装与引用说明](recording.md)在宿主机准备五个文件，再在开发容器内操作。在线实验需要 `/datasets/Gazebo/models/legbot/BuildingFull` 及其引用的资源。每个新终端先进入 `/workspace` 并加载 ROS 2，构建后再加载工作区。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/navlab_simulation
source install/setup.bash
ros2 launch navlab_simulation simulation.launch.py
```

默认打开完整建筑、桥接和 RViz，平台静止，雷达默认倒装 180°，扫描中心起始离地 0.50 m，IMU 使用 `noisy`。独立的[斜装](reports/forward_lidar/tilt.md)、前向竖装和倒装录制见[上下楼与 IMU 核查](reports/forward_lidar/README.md)。也可以从仓库根目录运行 `./navlab.sh simulation imu_profile:=noisy`。两种启动方式任选一种，用 Ctrl+C 停止。修改包内资源、插件或脚本后重新构建。

- 直接巡航可追加 `follow:=true`，自定义路线可追加 `waypoints:=/绝对路径/route.yaml`。
- 无界面采集可追加 `headless:=true rviz:=false`，GPU 雷达仍需要可用的渲染环境。
- 平台关闭重力，通过真值反馈跟踪三维位置，朝向随速度变化。航点第四列只作备注。该实验不验证实体碰撞、爬楼能力或自主避障。

### 从静止开始录包

本节使用[南线默认航点](../src/navlab_simulation/config/waypoints.yaml)上楼。需要北线、其他角度或下楼时，可选[菜单 1 → 5 自动录包](recording.md)，也可使用[独立录制脚本](reports/forward_lidar/README.md#北线录包与参数)。包名只决定保存目录。

保持 `follow:=false`，另开两个同域终端，从仓库根目录使用一个未占用的包名。先等录制器收到时钟、订阅传感器，再启动巡航。录制命令使用仿真时钟和[录制 QoS](../src/navlab_simulation/config/record_qos.yaml)。

```bash
# 终端 2
./navlab.sh record building_full_south_inverted_h50cm_ascent_noisy_repeat
# 终端 3
./navlab.sh follow
```

确认停车后保留几秒静止数据。先在终端 2 按 Ctrl+C 并等 MCAP 写盘结束，再关闭仿真。用 `./navlab.sh check-bag bags/building_full_south_inverted_h50cm_ascent_noisy_repeat` 核对时间戳。

<details>
<summary>早期 02 录包命令，仅供追溯</summary>

02 使用旧的运动模型，下方命令未使用现行的仿真时钟录制选项和 QoS 配置。当前模型无法精确复刻当时的输入。

```bash
# 终端 2，输出目录需尚不存在
cd /workspace
ros2 bag record -s mcap -o bags/building_full_02 /clock /tf /ground_truth/odom /lidar/points /lidar/imu /cmd_vel

# 终端 3
cd /workspace
source install/setup.bash
ros2 run navlab_simulation follow_waypoints --ros-args -p use_sim_time:=true
```

等到“全部航点完成，停车”后，在录包终端按 Ctrl+C，执行 `ros2 bag info bags/building_full_02` 检查六个话题是否都有数据。

</details>

### 离线回放与验收

先停止在线仿真和巡航。两个容器终端都进入 `/workspace`，执行 `source install/setup.bash`，设置相同的独立域，例如 `export ROS_DOMAIN_ID=167`。以下以南线水平正装 0.70 m 的旧 04 包为例，可换为刚录制的新包。使用包内已有的 `/clock`，省略 `/cmd_vel`，避免重复时钟和控制指令。

```bash
# 终端 1
rviz2 -d "$(ros2 pkg prefix --share navlab_simulation)/rviz/lidar.rviz" --ros-args -p use_sim_time:=true

# 终端 2
ros2 bag play bags/building_full_south_upright_ascent_noisy --topics /clock /tf /ground_truth/odom /lidar/points /lidar/imu
```

RViz 默认在 `lidar_link` 显示单帧。检查多帧时把 Fixed Frame 改为 `odom`，点云 Decay Time 设为 3 秒。转弯时观察静止墙面和柱子是否出现重影。这里的 TF 来自仿真真值，仅用于可视化检查。正式建图时隔离录制的真值 TF，使用前端在点云参考时刻估计的位姿。

## 历史进度记录

以下勾选状态保留当时的记录，当前支持范围以[仿真模块说明](../src/navlab_simulation/README.md)为准。

- [x] 创建并核对目录和文件名。
- [x] 编写并验证第一个 SDF 世界。
- [ ] 添加地面和障碍物，观察可视几何与碰撞几何的区别。
- [x] 加载 Legbot 完整场地，完成 SDF 校验和无界面仿真测试。
- [ ] 实现鼠标取点，显示世界坐标并发布 ROS 2 话题 `/clicked_point`。
- [x] 添加三维雷达和 IMU，检查 Gazebo 发布的传感器数据。
- [x] 桥接 ROS 2 话题，在 RViz 中查看点云和坐标系。
- [x] 完成 ROS 2 软件包配置，通过 launch 文件统一启动。
- [x] 设置可重复的变速轨迹，录制并短时回放 rosbag2。
- [ ] 在 odom 下检查多帧点云的几何对齐。

## 实验 01 · 加载自定义世界

在容器终端直接运行 [worlds/empty.sdf](../src/navlab_simulation/worlds/empty.sdf)。它已经包含地面、光源和红色立方体，与 Gazebo 自带的同名空场景不同。直接加载 SDF 无需编译 ROS 2 软件包。

```bash
cd /workspace/src/navlab_simulation
gz sdf -k worlds/empty.sdf
gz sim -v 4 worlds/empty.sdf
```

- `gz sdf -k` 检查 SDF 格式。当前文件返回 `Valid.`，物理效果需要在运行时观察。
- `gz sim -v 4` 启动仿真并显示详细日志。在实体树中查找 `ground_plane` 和 `red_box`，点击播放，观察仿真时间。
- `gz sim -r worlds/empty.sdf` 启动即播放。排错时可用 `gz sdf -k worlds/empty.sdf && gz sim -r -v 4 worlds/empty.sdf`，检查通过才启动。
- `Ctrl+C` 停止本次仿真。修改 SDF 后重新加载。实时因子 RTF 为仿真时间增量除以实际时间增量，接近 1 时两者基本同步。

## 实验 02 · 地面与落体

世界 `navlab_world` 的重力为 `0 0 -9.81` m/s²。平行光 `sun`、地面和红色方块都直接放在 `<world>` 下。

| 元素 | 在当前场景中的作用 |
| --- | --- |
| `model`、`link` | 模型组织刚体。此处地面和方块各有一个刚体。 |
| `pose` | 依次为 x、y、z（米）和 roll、pitch、yaw（默认弧度）。当前模型位姿相对世界坐标系。 |
| `static` | 地面为 true，保持固定。方块为 false，受重力影响。 |
| `visual`、`material` | 描述外观。ambient 和 diffuse 使用 RGBA，分别控制环境光和漫反射颜色。 |
| `collision` | 定义物理接触形状。GPU 雷达主要采样视觉几何体，视觉与碰撞几何不一致时，测距与碰撞结果可能不同。 |
| `plane`、`box` | 地面法向量为 +Z，显示尺寸为 20 × 20 m，碰撞平面可能无限延伸。方块各边长 1 m。 |

方块初始位姿为 `2 0 5 0 0 0`。播放前观察初始高度，再播放并选中方块查看位姿。正常落地后中心高度应接近 0.5 m，因为模型原点在方块中心。若要固定在地面上，将方块的 `static` 改为 `true`，位姿改为 `2 0 0.5 0 0 0`。

## 实验 03 · 复用现成场景（待运行）

先用 Nav2 示例包提供的 Depot 世界。世界文件定义物理系统与传感器插件，通过 `<include>` 引用 OpenRobotics 在 Gazebo Fuel 发布的 Depot 模型。首次加载需要联网下载模型，之后可复用本地缓存。

```bash
worlds="$(ros2 pkg prefix --share nav2_minimal_tb4_sim)/worlds"
xacro "$worlds/depot.sdf" headless:=false > /tmp/navlab_depot.sdf &&
  gz sim -r -v 4 /tmp/navlab_depot.sdf
```

`ros2 pkg prefix --share` 定位已安装包的资源目录。示例文件虽以 .sdf 结尾，仍含 Xacro 条件，先展开到临时文件，保留原文件。检查实体树和场景几何是否加载完整。若只看到空白，先查看终端的资源下载与 URI 错误。

需要自己组合场景时，可在独立世界的 `<world>` 内引用同一个模型。不要在已有 Depot 的示例中重复添加。

```xml
<include>
  <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot</uri>
  <name>depot</name>
  <pose>0 0 0 0 0 0</pose>
</include>
```

保留小场景作为已知尺寸的测距基准。大型环境用于观察遮挡和通道。复现实验时记录资源版本，分发模型前核对许可。参见 [Gazebo 官方 Fuel 模型导入指南](https://gazebosim.org/docs/harmonic/fuel_insert/)。

## 本地场景

容器将 `~/Datasets` 只读挂载到 `/datasets`，模型位于 `/datasets/Gazebo/models`。两个搜索变量 `GZ_SIM_RESOURCE_PATH` 和 `SDF_PATH` 都包含该目录。模型内部的网格和材质 URI 也要包含来源目录。

| 世界文件 | 资源示例 |
| --- | --- |
| depot.sdf | `model://fuel/depot` |
| building.sdf | `model://legbot/Building`，网格为 `model://legbot/Building.dae` |
| building_full.sdf | [Legbot_3D_Nav 的开源仿真地图](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf)已封装为 `model://legbot/BuildingFull`。西侧为圆柱和拱门，东侧建筑位于 (13, 0, 0) |
| indoor.sdf | `model://cmu/indoor` |
| forest.sdf | 采用 CMU 的 forest.world 布局，引用 `model://cmu/forest/` 下的各项资源 |

    cd /workspace/src/navlab_simulation
    gz sdf -k worlds/depot.sdf
    gz sim -r worlds/depot.sdf

## 实验 04 · 在 Legbot 场地中查坐标

当前[完整场地](../src/navlab_simulation/worlds/building_full.sdf)还会加载带 IMU 和运动插件的雷达平台。直接运行 Gazebo 时，先按[快速复现实验](#快速复现实验)构建仿真包，再在容器内加入插件搜索路径。仅查模型坐标时无需启动 ROS 桥接或巡航。

```bash
cd /workspace
source install/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(ros2 pkg prefix navlab_simulation)/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
cd /workspace/src/navlab_simulation
gz sdf -k worlds/building_full.sdf && gz sim -r worlds/building_full.sdf
```

如果只看到建筑，先确认加载的是 `building_full.sdf`。两个场景共用 `Building.dae`。室外障碍物和建筑的摆放位置定义在宿主机的 `~/Datasets/Gazebo/models/legbot/BuildingFull/model.sdf` 中。

### 查找已知物体的位置

1. 在 Gazebo 的 **Entity Tree** 中展开 `tower → BuildingFull → flat_cylinder_field`，选中 `cylinder_01`。
2. 在 **Component Inspector** 中查看 **Pose**。选中不同层级时，显示的是对应实体的位姿。
3. 在容器中查看同一个圆柱的定义，核对位置和尺寸。

```bash
grep -A 3 '<link name="cylinder_01">' /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
```

圆柱的 `<pose>-28 -9.5 0.70 0 0 0</pose>` 依次给出位置 XYZ（米）和绕三个轴的转角（弧度）。这里父模型 `flat_cylinder_field` 和 `BuildingFull` 都没有平移或旋转，所以圆柱中心的世界坐标就是 `(-28, -9.5, 0.70)`。圆柱高 1.40 m，因此底面中心的 Z 为 0，顶面中心的 Z 为 1.40 m。

### 区分模型原点和目标点

完整场地长 64 m、宽 32 m，西侧为负 X，东侧为正 X，地面为 Z = 0。以下坐标只适用于完整场地。

| 参考位置 | 世界坐标（米） | 用途 |
| --- | --- | --- |
| 场地中心的地面 | `(0, 0, 0)` | 两个区域的分界处 |
| 第一个圆柱的底面中心 | `(-28, -9.5, 0)` | 校验障碍物位置，该点被圆柱占用 |
| 建筑模型原点 | `(13, 0, 0)` | 确认建筑相对场地的偏移 |
| 建筑入口附近 | `X ≈ 7.5, Y ≈ 6` | 上游给出的接近位置，使用前检查地面高度和通行空间 |

嵌套实体的局部坐标需要通过父级位姿换算到世界坐标系。例如建筑在完整场地中沿 X 平移了 13 m，没有旋转。建筑坐标系中的点 `(x, y, z)` 对应世界坐标 `(x + 13, y, z)`。如果父级有旋转，还要先旋转局部坐标再加平移。

选中建筑只能查到建筑位姿。当前 Gazebo 场景未接入世界坐标取点插件。[RViz 配置](../src/navlab_simulation/rviz/lidar.rviz)另有 `Publish Point` 工具，目标话题为 `/clicked_point`。查看点坐标时应核对消息的 `frame_id`，默认显示坐标系是 `lidar_link`。
