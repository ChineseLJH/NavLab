# 四足导航可通行性算法选型

[架构](architecture.md) · [单层规划基线](reports/navigation_04/README.md) · [导航模块](../src/navlab_navigation/README.md)

[04 离线实测](reports/traversability_04/README.md)已对照 PCT 与 DFKI，三至四楼仅 PCT 双向有解。[回波追溯](reports/traversability_04/stair_audit/README.md)发现路径采样区高度来自楼梯板底面，仍需验证踏面支撑。两者都没有接入在线导航。下文保留选型依据。

## 已知地图的跨层通行

首次验证在 `maps/building_full/v001/map.pcd` 上单独运行 **PCT Planner 的层析建图模块**。目标是从完整 XYZ 得到各高度层的通行代价、地面高度和上方净空。输入不需要圆柱、楼梯或地面类别。保持定位地图只读，将派生地图和参数另存。单张二维栅格无法保留同一个 XY 上下两层的可行路径。

| 方案 | 输入与计算 | 输出和适配成本 |
| --- | --- | --- |
| [PCT Planner](https://github.com/byangw/PCT_planner) | PCD 水平切片。检查净空、局部高差和周围可支撑格比例，再膨胀障碍。[代价计算](https://github.com/byangw/PCT_planner/blob/main/tomography/scripts/kernels.py#L122-L183) | 多层代价图，可接上游的[层间连接与搜索](https://github.com/byangw/PCT_planner/blob/main/planner/scripts/planner_wrapper.py)。原版使用 ROS 1、CUDA 和 CuPy。可参考社区分支的[独立建图脚本](https://github.com/rvxfahim/PCT_planner/blob/main/tomography/scripts/run_standalone.py)，需给 04 增加场景配置 |
| [DFKI traversability_generator3d](https://github.com/dfki-ric/traversability_generator3d) | 多层表面地图（MLS）上拟合平面、检查坡度、台阶和方向约束 | C++ 输出带连接关系的三维通行图。适合对照方向约束。需先将点云转换为 MLS，并引入 Rock maps、PCL、CGAL 等。可选下游为 [ugv_nav4d](https://github.com/dfki-ric/ugv_nav4d)，需另验四足参数 |

NavLab 的 [BuildingFull 场景](simulation_notes.md)来自 Legbot。[Legbot 的 Jazzy 集成](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/ROS2-jazzy/docs/PROJECT_ANALYSIS_CN.md)用 PCT 生成跨层参考路径，SCAN 处理实时局部占据和避障。[上游跨层演示](https://github.com/Robot-Nav/Legbot_3D_Nav)默认使用 Gazebo 里程计。复用时应单独验证 NavLab 的估计位姿、地图坐标和目标高度。

## 在线局部感知

| 方案 | 输入与计算 | 输出和适配成本 |
| --- | --- | --- |
| [ETH traversability_estimation](https://github.com/leggedrobotics/traversability_estimation) | 已有高程图，按坡度、粗糙度和台阶过滤 | 局部可通行性图，可查询机身占地范围和路径。上游测试环境为 ROS 1 Noetic，适合作为几何规则对照 |
| [ETH elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy) | 结合位姿融合点云，在滚动高程图上做学习式通行性估计 | 适合有 NVIDIA GPU 的局部更新。可用[独立 Python 核心](https://github.com/leggedrobotics/elevation_mapping_cupy_core)先做点云回放，需匹配 CUDA 和 CuPy。高程图的属性层不能直接当成楼层连接 |

## 建议先验收什么

1. **圆柱与拱门**。复用 [C4 起终点和净空复核](reports/navigation_04/README.md)。检查圆柱及机身余量内无穿越、拱门中间在净空允许时可通行。记录未观测区域如何处理。
2. **楼层连接**。选择上下重叠的 XY 及不同高度目标。分别检查上行、下行路径是否沿实际支撑面连续连接。堵住唯一通道时应报告无解，不能穿楼板或跨空洞。
3. **能力参数**。固定地图，改变允许跨越高度、支撑比例和机身净空。记录连通性变化、错误放行与错误阻断，以及建图耗时、显存和查询耗时。使用独立的仿真几何做复核，不把真值当作规划输入。

这些检查只能验证地图与规划。当前六自由度雷达载体不能验证足端接触、步态或实际上下楼能力。
