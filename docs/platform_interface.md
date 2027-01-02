# 下位机运动接口 v1 · Gazebo 平面控制

[模块输入输出](module_io.md) · [仿真配置](../src/navlab_simulation/README.md) · [碰撞体与楼梯验证约定](body_geometry.md) · [BuildingFull 验收](reports/platform.md)

第一版只约定上位机与运动执行端之间的 ROS 2 接口。上位机决定下一时刻的机体速度，执行端检查指令、限制速度和加速度、处理断流并回报执行情况。当前由 Gazebo 的 [MotionSystem](../src/navlab_simulation/src/motion_system.cpp) 扮演执行端。上位机可以是接口测试脚本，或[平地闭环避障实验](workflows.md#闭环导航实验)的控制器。默认 MPPI 读取机体系施加速度，输出平面速度指令。跨层实验单独使用 direct 仿真升降，不通过平台 v1。

例如，上位机要求向左平移 0.30 m/s，发送 `linear.y = 0.30`，其余五项为零。插件逐步加速，反馈从零升到 0.30 m/s。收到新鲜的全零指令后开始减速，此时命令状态仍为 `active`。判断停车还要看速度。

## 消息约定

| 方向 | ROS 2 话题 | 类型 | 内容 |
| --- | --- | --- | --- |
| 上位机 → 执行端 | `/platform/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 建议 20 Hz，单一发布者。每条指令都要更新生成时间 |
| 执行端 → 上位机 | `/platform/applied_velocity` | `geometry_msgs/msg/TwistStamped` | 默认 50 Hz，当前物理步经过插值、限速和加速度约束后交给 Gazebo 的机体速度 |
| 执行端 → 上位机 | `/platform/status` | `std_msgs/msg/String` | 默认 50 Hz，当前命令状态。无时间戳，不与速度逐帧配对 |

[桥接配置](../src/navlab_simulation/config/platform.yaml)使用可靠传输、易失性，桥端收发队列配为 1。每个物理步只处理最新到达的待处理命令。状态是周期快照，短暂变化可能落在两次采样之间。接口不提供逐条确认或多发布者仲裁。

两种速度消息的 `header.frame_id` 均为 `base_link`，当前与仿真载体 `lidar_link` 重合。X 向前、Y 向左、Z 向上。正 `angular.z` 从上方看为逆时针左转。倒装雷达不改变控制方向。

| 字段 | 单位 | 约束 |
| --- | --- | --- |
| `linear.x`、`linear.y` | m/s | 可正可负，合速度上限 1.2 m/s，超限按比例缩放。加速与制动上限各 0.6 m/s² |
| `angular.z` | rad/s | 范围 [−1.0, 1.0]，角加速度上限 1.5 rad/s² |
| `linear.z`、`angular.x`、`angular.y` | m/s、rad/s、rad/s | 必须为零。平面模式不接收升降、滚转或俯仰 |

数值来自[当前模型](../src/navlab_simulation/models/lidar_platform/model.sdf)，仅适用于这台模拟载体。速度反馈表明插件施加了哪条速度，不能证明足端未打滑或机体已到达目标。定位继续使用估计位姿。仿真真值仅供独立验收与原采集巡航使用。

## 时钟、状态与停车

上位机和执行端共用仿真时钟。发布者使用 `use_sim_time:=true`，等 `/clock` 开始推进后再发送。命令时间取生成时刻，反馈时间取施加时刻。两者都用秒和纳秒。

| 状态 | 进入条件 | 执行行为 |
| --- | --- | --- |
| `waiting` | 启动或仿真重置 | 清除历史，保持静止 |
| `active` | 新命令有效，时间戳严格晚于上次接受的命令 | 更新目标，包括全零目标。仍在有效期内的重复或乱序戳忽略，不续期 |
| `timeout` | 自上次接受的指令生成时刻起已满 0.50 s，没有更新 | 目标归零，按制动限制减速 |
| `rejected` | 时间戳非正、来自未来或已满 0.50 s，坐标系错误，分量非有限或使用禁用轴 | 拒绝整条指令，立即开始受限制动 |

- `timeout` 和 `rejected` 都允许后续有效新命令恢复。仿真暂停会冻结计时与反馈，恢复时检查最新待处理命令。时间回退按重置处理。
- 正常停车、任务取消或定位失效时，上位机应持续发送带新时间戳的零速，检查连续多帧新鲜速度接近零。反馈缺失时将运动状态视为未知。平地实验会检查定位新鲜度，反馈断流时依赖平台超时制动。
- 0.50 s 是开始超时制动的时间。以 0.30 m/s 横移时，断流后仍可能走约 0.21 m，见[测量条件](reports/platform.md)。普通零速与断流保护都不提供硬件急停。

## 在仿真中运行

准备好 [BuildingFull 模型与开发容器](recording.md)后，在仓库根目录启动。默认 `control:=direct` 保持原采集行为。两种模式每次仅启用一种，切换需重启。

```bash
./navlab.sh simulation control:=platform follow:=false
```

无界面可追加 `headless:=true rviz:=false`。平台模式拒绝同时开启 `follow:=true`。通用桥仍可见旧的 `/cmd_vel`，运动插件只监听新入口。原 `record` 命令仍录制六个采集话题，不包含平台接口。

另一个已加载 ROS 2 环境的容器终端可查看反馈，使用与启动端相同的 ROS 域。下例使用根脚本默认域。

```bash
export ROS_DOMAIN_ID=168
ros2 topic echo /platform/status --once
ros2 topic echo /platform/applied_velocity --once
```

需要直接跑运动测试时，关闭手动启动的场景，执行[自动验收](reports/platform.md)。脚本自行启动无界面场景并在结束时关闭。发送端示例见 [check_platform.py](../src/navlab_simulation/test/check_platform.py)，它直接使用最近的反馈仿真时间构造测试指令。

## 实机接入时再确定

实机适配器应说明可用轴、真实限速、时钟同步、反馈测量来源、使能和故障处理。硬件急停与故障复位需要结合底盘单独定义。当前没有指定串口、CAN 或厂商 SDK，也没有接入步态、关节控制、机身碰撞或楼梯模式。
