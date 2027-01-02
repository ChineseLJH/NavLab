# Gazebo 下位机接口 v1 验收

2027-01-02 · NavLab 基线 `cf737a2` 加[平面控制接口 v1](../platform_interface.md)。ROS 2 Jazzy、Gazebo Sim 8.11.0、BuildingFull 默认起点 (−26, 6, 0.50) m、带噪声 IMU。采用默认 1 ms 物理步长和[原运动参数](../../src/navlab_simulation/models/lidar_platform/model.sdf)。本次使用脚本指令，不加载地图或导航控制器。

| 输入 | 复测结果 |
| --- | --- |
| 平台模式下仅向旧 `/cmd_vel` 发送 1 m/s 前进指令 | 保持 `waiting`，位置不变 |
| 前进 0.30 m/s 持续 1 s 后主动发零速 | 停稳后 X 从 −26.00 m 变为 −25.70 m |
| 左移 0.30 m/s 达到匀速后停止发送 | 状态转为 `timeout`，约 0.96 s 后反馈归零，继续移动约 0.213 m |
| 偏航指令 2 rad/s 持续 1 s 后发零速 | 限至 1 rad/s，累计左转约 0.999 rad。随后前进方向与新机头方向偏差低于 0.01 rad |
| 运动中发送 `map` 系指令，另测非零 Z、过期 0.6 s、未来 1 s 和 NaN | 各项均进入 `rejected`，速度归零。各项之间用有效零速恢复 |
| 重发同一时间戳的 0.10 m/s 指令 0.35 s，再等待 0.45 s | 进入 `timeout` 且已停稳，重复命令未续期 |
| 机体系 (1.2, 1.6) m/s | 限至 (0.72, 0.96) m/s，合速度 1.2 m/s。全程高度不变 |

按反馈时钟每约 50 ms 发一条指令。断流起点为脚本停止续发时的反馈帧，距最后一次发令约 40 ms。停车时间取其后第一帧横向速度绝对值小于 10⁻⁶ m/s 的反馈。位移由独立的 50 Hz 真值位置差计算，末尾 6 帧位置不再变化。反馈间隔实测 20 ms。三个 ROS 端点均为可靠、易失。以上为仿真复测样本，不能据此推定实机制动距离。

## 复现

在已准备好建筑模型和 GPU 渲染的开发容器内，选择空闲 ROS 域。测试自动启动和关闭仿真。第二个脚本单独复查原六自由度模式。

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/navlab_simulation
source install/setup.bash
ROS_DOMAIN_ID=184 python3 src/navlab_simulation/test/check_platform.py
ROS_DOMAIN_ID=182 python3 src/navlab_simulation/test/check_motion.py
```

两项均通过。另用 `control:=platform follow:=true` 确认 launch 在启动 Gazebo 前拒绝冲突配置。详见[平台测试](../../src/navlab_simulation/test/check_platform.py)和[原运动测试](../../src/navlab_simulation/test/check_motion.py)。
