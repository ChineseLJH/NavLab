# 先验地图定位接口定义表

[文档首页](README.md) · [在线定位](workflows.md#在线定位) · [离线复测](workflows.md#离线复测) · [定位实验](reports/README.md#建图和定位)

定位模块默认用 3D-BBS 对单帧扫描做全图初始化，再将机体系扫描配准到同一版三维地图。任一前端只要满足下表的时钟、坐标系和消息约定，就可以独立搭配 `gicp`、`vgicp` 或 `ndt`。默认使用 GICP。也可给定初值跳过全图搜索。楼层识别、导航栅格和跟踪丢失后的自动寻回尚未接入。

[全系统输入输出](module_io.md) · [定位各步骤的输入输出](module_io.md#c-先验地图定位) · [定位节点](../src/navlab_localization/scripts/localization_node.py) · [Python 适配器](../src/navlab_localization/navlab_localization/registration.py) · [C++ 接口](../src/navlab_localization/src/registration/matcher.hpp) · [算法配置](../src/navlab_localization/config/registration.yaml) · [第一轮报告](reports/localization_03/README.md)

## 1. 数据流与坐标系

```mermaid
flowchart LR
  M["地图版本与校验"] --> T["目标地图索引"]
  F["里程计前端"] -->|"/lio/odom"| S["同时间戳配对"]
  F -->|"/lio/cloud_body"| S
  M --> B["3D-BBS 全图搜索"]
  S -->|未初始化| B
  B -->|候选位姿| A["Registration"]
  I["可选初始 map → odom"] --> L["Localizer"]
  S --> L
  L -->|"扫描、预测位姿"| A
  T --> A
  A -->|"Match"| L
  L --> P["map → odom 与 map 下的机体位姿"]
  L --> D["配准诊断"]
```

`T_A_B` 把 B 系中的坐标变换到 A 系。位姿统一为 `[x, y, z, qx, qy, qz, qw]`，平移单位 m，四元数模长允许误差 1e-4。时间取传感器时间戳，内部为非负整数 ns。地图和扫描都用米。

| 变换 | 生产方 | 使用方式 |
| --- | --- | --- |
| `T_odom_body` | 里程计前端 | 连续的 `odom → base_link`，定位模块只读 |
| `T_map_odom` | Localizer 或启动参数 | 自动模式首次成功前为空，已有修正时拒绝配准保持原值 |
| `T_map_body_guess` | Localizer | `T_map_odom × T_odom_body` |
| `T_map_body` | Registration | 本帧扫描到先验地图的刚体变换。接受时计算 `T_map_odom = T_map_body × inverse(T_odom_body)` |
| `T_map_world` | 离线评分器 | 用建图首帧与该时刻仿真真值确定。只用于评分，定位器不读真值 |

已知的是首帧机体位姿时，先用该帧里程计按上式计算初始 `T_map_odom`。只有地图与本次里程计原点及朝向一致，才使用单位变换。每个时刻只应有一个模块发布 `map → odom`。

## 2. ROS 2 话题

节点名为 `/localization`，可执行文件为 `navlab_localization/localization_node`。定位节点的订阅和发布均使用 Reliable、Volatile、Keep Last 16。上游[前端节点](../src/navlab_localization/scripts/frontend_node.py)发布里程计时队列深度为 16，发布机体系点云时为 8。定位节点的 `TimeSynchronizer` 另为两路输入各缓存 16 帧，按时间戳精确配对。未配对的样本不触发计算，超出队列后淘汰。

| 方向 | 话题 | ROS 2 类型 | 坐标系与字段 | 时机与异常处理 |
| --- | --- | --- | --- | --- |
| 输入 | `/lio/odom` | `nav_msgs/msg/Odometry` | `header.frame_id=odom`，`child_frame_id=base_link`，读 `pose.pose` | 时间戳与扫描相同，忽略速度和协方差 |
| 输入 | `/lio/cloud_body` | `sensor_msgs/msg/PointCloud2` | `base_link`，XYZ 为 FLOAT32，字节偏移 0、4、8 | 取有限点，支持额外字段。上游负责外参和去畸变 |
| 输出 | `/localization/pose` | `geometry_msgs/msg/PoseStamped` | `frame_id=map`，表示 `base_link` 的位姿 | 首次接受后按配对频率输出。两次配准之间由最新里程计推算 |
| 输出 | `/tf` | `tf2_msgs/msg/TFMessage` | 仅 `map → odom` | 与 pose 同戳，受 `publish_tf` 控制 |
| 输出 | `/localization/status` | `diagnostic_msgs/msg/DiagnosticArray` | `status[0].name=navlab/localization`，`hardware_id` 为实际地图版本 | 每次配准或输入异常发一条，详见第 5 节 |

拒绝配准或输入异常后暂停发布 pose 和 TF，下一次配准仍以上次有效修正量预测。重新接受后恢复发布。只有配对输入才能触发诊断，消费者需要自行检查时间戳是否过期。节点当前不提供重置服务、动态换图或自动丢失检测。

## 3. 启动参数和地图文件

| 参数 | 类型 | 默认值 | 约定 |
| --- | --- | --- | --- |
| `map_id` | string | 必填 | `building_full/v001` 或地图名。仅给名称时在启动时解析最新版本。相对工作区根目录的 `maps/` |
| `method` | string | `gicp` | `gicp`、`vgicp`、`ndt`，与前端名称独立 |
| `initial_map_odom` | double[7] | 未设置 | 省略时启用 3D-BBS，显式给定时直接使用初始修正，顺序见第 1 节 |
| `bbs_config` | string | 空 | 自动初始化使用的 YAML 路径。空值选择安装目录 config/bbs.yaml |
| `update_hz` | double | 1.0 | 正数。首对立即配准，之后按传感器时间间隔限频，不补算跳过的帧 |
| `publish_tf` | bool | true | 已有其他全局 TF 发布者时设为 false |
| `config` | string | 空 | 空值读取安装目录 `config/registration.yaml`，也可指定自有 YAML 文件 |

| 地图文件 | 格式 | 读取与校验 |
| --- | --- | --- |
| `run.json` | `navlab.map.v1` | [地图库](../src/navlab_mapping/navlab_mapping/catalog.py)校验版本、地图系、轨迹类型、数量、范围与 SHA-256 |
| `map.pcd` | 二进制 XYZ，float32 | 在 `map` 系表达。初始化时降采样和建立目标索引，后续复用 |
| `frontend.tum` 或 `optimized.tum` | TUM | 根据清单校验完整性。在线位姿预测只使用当前里程计 |

在线模式只需要导出的地图版本及当前传感器输入。参数在启动时读取，切换地图、方法、起点或处理时钟回跳时重新启动节点。

## 4. 配准算法与配置

### 默认初始化

[3D-BBS 适配器](../src/navlab_localization/navlab_localization/bbs.py)读取校验后的 map.pcd，在 CPU 上构建多分辨率索引。要求地图和里程计重力方向一致。取同戳里程计的 ZYX 横滚和俯仰调平扫描，忽略位置和航向，在地图三维边界和整周航向内搜索。候选旋转为搜索得到的偏航乘以调平旋转。所选精配准方法用原始机体系扫描与该候选求解。可原地初始化，无需移动或累积扫描。

| [bbs.yaml](../src/navlab_localization/config/bbs.yaml) 键 | 默认值 | 含义 |
| --- | --- | --- |
| `resolution_m`、`depth` | 0.35 m、5 | 最细体素兼查询采样边长，最高层编号 5 |
| `threads`、`timeout_ms` | 4、5000 ms | CPU 线程数、单次搜索时限。上游在搜索循环内检查超时，实际耗时可能超过设置值。未含读盘、建索引和精配准 |
| `radius_m`、`min_points`、`max_points` | 18 m、64、768 | 半径内每体素取一点，超限用固定种子 73 抽样。点数不足时直接拒绝 |
| `min_score` | 0.5 | 上游占据命中比例须严格高于此值。分数不等于正确概率 |
| `max_refine_m`、`max_refine_deg` | 1.0 m、10° | 精配准与候选之间的最大平移和三维旋转变化，无法据此排除全部错误匹配 |

首次成功后释放全图索引，进入原有局部跟踪。搜索在同步回调内串行执行，可能超过更新周期并造成积压或丢帧。保持静止至首次定位，检查消息时间戳。未初始化时按更新间隔重试，跟踪期间的局部拒绝不触发全局重置。

### 精配准

| method | 上游与适配文件 | 地图准备 | 接受条件 |
| --- | --- | --- | --- |
| `gicp` | small_gicp · [small_gicp.cpp](../src/navlab_localization/src/registration/small_gicp.cpp) | 估计局部协方差，建立 KD 树 | 上游收敛且内点数达到阈值 |
| `vgicp` | small_gicp · [small_gicp.cpp](../src/navlab_localization/src/registration/small_gicp.cpp) | 以协方差点云生成高斯体素地图 | 同 GICP |
| `ndt` | ndt_omp · [ndt.cpp](../src/navlab_localization/src/registration/ndt.cpp) | 构建 NDT 网格，固定 DIRECT7 邻域 | 上游收敛、迭代数未超限、变换得分有限且大于零 |

所有方法都检查结果有限、旋转正交且行列式为正。下表对应 YAML 的 `common` 和所选算法段，算法段可覆盖公共项。缺少、拼错或设置非正值的参数会导致初始化失败。

| 键 | 类型与单位 | GICP | VGICP | NDT-OMP | 含义 |
| --- | --- | ---: | ---: | ---: | --- |
| `threads` | int | 4 | 4 | 4 | 并行线程数 |
| `voxel_m` | float，m | 0.10 | 0.10 | 0.10 | 地图与扫描降采样边长，独立于地图导出体素 |
| `max_iterations` | int | 20 | 20 | 30 | 最大迭代次数 |
| `neighbors` | int，≥3 | 10 | 10 | — | 协方差邻域点数 |
| `min_inliers` | int，≥3 | 3 | 3 | — | 最少内点数 |
| `max_distance_m` | float，m | 1.0 | 1.0 | — | 对应点最大距离 |
| `translation_eps_m` | float，m | 0.001 | 0.001 | — | 平移收敛阈值 |
| `rotation_eps_rad` | float，rad | 0.00174533 | 0.00174533 | — | 旋转收敛阈值，约 0.1° |
| `resolution_m` | float，m | — | 1.0 | 1.0 | 高斯体素或 NDT 网格边长 |
| `step_size` | float | — | — | 0.1 | NDT 线搜索步长参数 |
| `transformation_eps` | float | — | — | 0.01 | NDT 变换增量收敛阈值 |

## 5. 适配接口和失败语义

| Python 接口 | 输入 | 输出或副作用 |
| --- | --- | --- |
| `settings(method, path=None)` | 算法名、可选配置路径 | 合并并校验后的参数字典 |
| `Registration.from_map(method, ref, config=None)` | 算法、地图名或版本、配置路径 | 已校验地图并建好索引的实例，`map_id` 为解析后的版本 |
| `Registration(method, target, config=None)` | 直接传入地图系 N×3 XYZ | 供离线和测试使用，调用方负责地图来源，`map_id=None` |
| `align(scan, map_body_guess)` | 机体系 N×3 点云、预测位姿 | `Match`。单实例串行调用，不维护里程计历史 |
| `close()` | 无 | 释放本实例索引，可重复调用。推荐使用 `with` |
| `localizer_from_map(method, ref, config=None, initial=None, bbs_config=None)` | 地图、方法、可选配置和修正 | 上下文管理器，构造并释放精配准器与可选搜索器 |
| `Localizer(registration, initial_map_odom, search=None)` | 已初始化的适配器、初始修正与搜索器二选一 | 持有 `map_odom`、`last_stamp`、`last_accepted`，时间字段初始为 None |
| `predict(odom_body)` | 当前里程计位姿 | 预测的地图系位姿，尚无修正量时抛出 RuntimeError |
| `update(stamp_ns, odom_body, scan)` | 严格递增的整数时间戳、同戳里程计与扫描 | 返回 Match。只在接受时修改修正量和 `last_accepted`，正常返回时记录 `last_stamp` |

| Match 字段 | 类型 | ROS 2 诊断映射与语义 |
| --- | --- | --- |
| `status` / `accepted` | str / bool | `message` 为状态名，只有 accepted 为真 |
| `map_body` | float64[7] 或 None | 接受时用于更新 TF，拒绝时为 None |
| `iterations` | int | 求解器迭代次数，未求解时为 0 |
| `inliers` | int 或 None | GICP 系列内点数，NDT 无此字段 |
| `score` | float 或 None | GICP 系列为上游优化误差，NDT 为 transformation probability。两者量纲和方向不同，不跨算法比较 |
| `elapsed_ms` | float | 本帧配准墙钟耗时，初始化时包含全局搜索，不含地图准备与 ROS 传输 |
| `bbs_ms`、`bbs_score` | float 或 None | 初始化时的预处理与粗搜索毫秒数、返回候选的命中比例。局部跟踪时均为空 |

诊断 `values` 使用字符串键值，包含 `method`，正常配准时另带以上统计量和最近一次成功时间 `last_accepted_ns`，不可用字段省略。接受仅表示通过本算法门限，仍有可能匹配到重复场景。

| 原生返回码 | Python 状态 | 诊断 | 触发条件 |
| ---: | --- | --- | --- |
| 0 | `accepted` | OK | 通过算法和公共检查 |
| 1 | `insufficient_points` | WARN | 扫描点数或降采样后点数不足 |
| 2 | `not_converged` | WARN | 未收敛或 NDT 迭代超限 |
| 3 | `no_support` | WARN | 内点不足或 NDT 无有效匹配得分 |
| 4 | `invalid_solution` | WARN | 非有限结果或旋转无效 |
| — | `bbs_timeout`、`bbs_no_match` | WARN | 全局搜索超时或没有候选通过得分阈值。保持未定位 |
| — | `bbs_inconsistent` | WARN | 精配准偏离粗定位超过限制，丢弃本次结果 |
| −1 | RuntimeError | ERROR | 原生求解抛出异常，详情由 registration_error 返回 |
| — | ValueError | ERROR | 输入为空、非有限、位姿或坐标系非法、时钟逆序等。初始化错误直接终止启动 |

[私有 C 接口](../src/navlab_localization/src/registration/registration.cpp)由 Python 绑定调用。点云为连续 float32[N,3]，位姿为连续 float64[7]。输入内存只需在调用期间有效。每个句柄拥有自己的目标索引。

| 符号 | 参数顺序 | 返回 |
| --- | --- | --- |
| `registration_init` | method 字符串、Options 指针、地图 XYZ 指针、int 点数 | 不透明句柄，失败返回空指针 |
| `registration_align` | 句柄、扫描 XYZ 指针、int 点数、初值指针、输出位姿指针、Stats 指针 | 上表状态码，仅 0 写入输出位姿 |
| `registration_error` | 无 | 当前线程最近一次异常文本 |
| `registration_close` | 句柄 | void，每个句柄释放一次 |

`Options` 的 ABI 顺序按 [matcher.hpp](../src/navlab_localization/src/registration/matcher.hpp) 定义，先放 4 个 int，再放 7 个 double。Stats 按顺序为 int iterations、int inliers、double score。Python 层将 −1 内点数与不可用的分数转换为 None。

[3D-BBS 原生接口](../src/navlab_localization/src/registration/bbs.cpp)单独编译为 libnavlab_bbs.so。bbs_init 接收地图 XYZ、点数、分辨率、层级、线程数、超时毫秒数和最低得分，返回独立句柄。bbs_search 接收句柄、调平后的查询 XYZ、点数和 float64[5] 输出区，成功写入 xyz、偏航弧度和命中比例。返回 0 成功、1 超时、2 无候选、−1 异常。bbs_error 读取线程内异常消息，bbs_close 释放句柄。

## 6. 构建与运行

在 Jazzy 容器的 `/workspace` 根目录执行。已有工作区用 `--skip-existing` 补齐新增库，新环境另按[第三方说明](../src/third_party/README.md)初始化 FAST-LIO2 子模块。

```bash
source /opt/ros/jazzy/setup.bash
vcs import src/third_party --skip-existing < src/third_party/third_party.repos
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_* --packages-up-to navlab_localization
source install/local_setup.bash
```

打开根菜单第 5 项，或运行以下命令。在线模式只启动定位节点，需另行提供第 2 节的前端话题。根脚本统一使用 `NAVLAB_DOMAIN_ID`，默认 168。若前端没有通过根脚本启动，先将 `NAVLAB_DOMAIN_ID` 设为该前端的 `ROS_DOMAIN_ID`。若直接使用 `ros2 run navlab_localization localization_node` 或 `ros2 topic echo`，同样要在对应终端设置匹配的 `ROS_DOMAIN_ID`。

默认自动定位可运行 `./navlab.sh localize --ros-args -p map_id:=building_full/v001`。下方显式传入单位初值以跳过搜索，仅适用于地图与当前里程计原点、朝向一致的情况。

```bash
./navlab.sh localize --ros-args \
  -p map_id:=building_full/v001 -p method:=gicp \
  -p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]" \
  -p update_hz:=1.0
```

### 离线接口

[回放入口](../src/navlab_localization/benchmark/run.py)共用同一套适配器。默认从未知位置初始化。真值仅在父进程评分时使用。每种方法单独启动进程。自动初始化前仅记录诊断，首次成功后才输出轨迹，跟踪拒绝时沿用旧修正量。

| 输入或产物 | 定义 |
| --- | --- |
| `map`、`query`、`output` | 地图版本、独立前端归档、新输出目录。评分需要建图来源目录及查询归档各自的 `ground_truth.tum` |
| `--init`、`--bbs-config` | 默认 `3d_bbs`，可指定配置路径。选 `identity` 复现同起点、同朝向的单位初值实验 |
| `--methods`、`--stride`、`--config` | 默认依次运行 gicp、vgicp、ndt。命令行默认每 10 帧配准，须为归档间隔的正整数倍。菜单若不能整除则沿用归档间隔。配置同在线参数 |
| `truth.tum`、`lio.tum`、`<方法>.tum` | 地图系真值、原始里程计、首次有修正量起的轨迹。自动模式下原始里程计无全局基准，不评分或绘图。列为秒、xyz、xyzw |
| `<方法>.txt` | 自有修正量起逐次更新的时间戳 ns、是否接受 0/1、墙钟 ms、进程 CPU ms、峰值 RSS KiB、修正量 xyz xyzw |
| `<方法>.jsonl` | 每次尝试的 stamp_ns、status、iterations、inliers、score、elapsed_ms、`cpu_ms`（进程 CPU 毫秒）、`rss_kib`（进程峰值 KiB）、bbs_score、bbs_ms |
| `results.json` | 地图版本和哈希、查询来源、初始化模式和配置、帧数、误差、耗时与内存统计。skipped_updates 为初始跳过次数，first_stamp_ns 为轨迹起始时间。全部尝试都计入墙钟耗时分位数、平均 CPU 时间和峰值内存。位置与姿态误差仅计算有效修正开始后的轨迹。全程无解记 uninitialized，保留计时，不生成修正轨迹 |

以下是[南线历史录包](reports/forward_lidar/README.md#南线历史录包)的复测示例。`building_full/v001` 来自带噪声的 04，查询用理想 IMU 的 03，路径保留录制时的旧名。

```bash
query=data/mapping/building_full_03/20261227_083143_812205/frontend
out=data/localization/replay_03
./navlab.sh localize --replay building_full/v001 "$query" "$out" --methods gicp vgicp ndt
python3 src/navlab_localization/benchmark/plot.py "$out"
```

绘图使用逐次诊断中的耗时，旧版无该字段时回退到修正日志。全程无解时图中标注 No global fix。

### 接口测试

[全局初始化报告](reports/bbs_initialization/README.md)记录冷启动和回放对照。[初始化单测](../src/navlab_localization/test/test_bbs.py)检查调平、搜索重试、修正门限与索引释放。[离线回归测试](../src/navlab_localization/test/test_replay.py)覆盖延迟初始化、全程无解、修正日志缺失和显式单位初值。ROS 测试还会省略初值，先送无有效近点的扫描，确认不发位姿和 TF，再送正常扫描验证首次定位。

[单元测试](../src/navlab_localization/test/test_registration.py)覆盖坐标变换、拒绝回退、无效输入、三种原生适配器与资源释放。[ROS 2 测试](../src/navlab_localization/test/ros_smoke.py)通过根脚本启动节点。使用上例同起点归档的首帧，给初始修正量加入 0.5 m 平移和 5° 偏航，发送错时、正常、间隔内、地图外和恢复样本。检查地图系位姿与 TF 合成结果一致，并验证首帧相对同起点里程计的偏差小于 0.1 m 和 1°。该阈值仅用于此测试。选择空闲隔离域，不要与真实系统共用。

```bash
python3 -m unittest discover -s src/navlab_localization/test -v
ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 src/navlab_localization/test/ros_smoke.py building_full/v001 "$query"
```
