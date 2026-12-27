# 先验地图定位接口定义表

定位模块在已知初值下，将机体系扫描配准到一版三维地图。任一前端只要满足下表的时钟、坐标系和消息约定，就可以独立搭配 `gicp`、`vgicp` 或 `ndt`。默认使用 GICP。当前未接入无初值全局搜索、楼层识别、导航栅格和自动寻回。

[全系统输入输出](module_io.md) · [定位各步骤的输入输出](module_io.md#c-先验地图定位) · [定位节点](../src/navlab_localization/scripts/localization_node.py) · [Python 适配器](../src/navlab_localization/navlab_localization/registration.py) · [C++ 接口](../src/navlab_localization/src/registration/matcher.hpp) · [算法配置](../src/navlab_localization/config/registration.yaml) · [第一轮报告](reports/localization-03/README.md)

## 1. 数据流与坐标系

```mermaid
flowchart LR
  M["地图版本与校验"] --> T["目标地图索引"]
  F["里程计前端"] -->|"/lio/odom"| S["同时间戳配对"]
  F -->|"/lio/cloud_body"| S
  I["初始 map → odom"] --> L["Localizer"]
  S --> L
  L -->|"扫描、预测位姿"| A["Registration"]
  T --> A
  A -->|"Match"| L
  L --> P["map → odom 与 map 下的机体位姿"]
  L --> D["配准诊断"]
```

`T_A_B` 把 B 系中的坐标变换到 A 系。位姿统一为 `[x, y, z, qx, qy, qz, qw]`，平移单位 m，四元数模长允许误差 1e-4。时间取传感器时间戳，内部为非负整数 ns。地图和扫描都用米。

| 变换 | 生产方 | 使用方式 |
| --- | --- | --- |
| `T_odom_body` | 里程计前端 | 连续的 `odom → base_link`，定位模块只读 |
| `T_map_odom` | 启动参数，之后由 Localizer 更新 | 启动给定，拒绝配准时保持原值 |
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
| `initial_map_odom` | double[7] | 必填 | 初始 `T_map_odom`，顺序见第 1 节 |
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

| method | 上游与适配文件 | 地图准备 | 接受条件 |
| --- | --- | --- | --- |
| `gicp` | small_gicp · [small.cpp](../src/navlab_localization/src/registration/small.cpp) | 估计局部协方差，建立 KD 树 | 上游收敛且内点数达到阈值 |
| `vgicp` | small_gicp · [small.cpp](../src/navlab_localization/src/registration/small.cpp) | 以协方差点云生成高斯体素地图 | 同 GICP |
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
| `Localizer(registration, initial_map_odom)` | 已初始化的适配器、初始修正 | 持有 `map_odom`、`last_stamp`、`last_accepted`，时间字段初始为 None |
| `predict(odom_body)` | 当前里程计位姿 | 预测的地图系位姿，调用方负责判断跟踪状态 |
| `update(stamp_ns, odom_body, scan)` | 严格递增的整数时间戳、同戳里程计与扫描 | 返回 Match。只在接受时修改修正量和 `last_accepted`，正常返回时记录 `last_stamp` |

| Match 字段 | 类型 | ROS 2 诊断映射与语义 |
| --- | --- | --- |
| `status` / `accepted` | str / bool | `message` 为状态名，只有 accepted 为真 |
| `map_body` | float64[7] 或 None | 接受时用于更新 TF，拒绝时为 None |
| `iterations` | int | 求解器迭代次数，未求解时为 0 |
| `inliers` | int 或 None | GICP 系列内点数，NDT 无此字段 |
| `score` | float 或 None | GICP 系列为上游优化误差，NDT 为 transformation probability。两者量纲和方向不同，不跨算法比较 |
| `elapsed_ms` | float | 单次 align 的墙钟耗时，含本帧预处理，不含地图准备与 ROS 传输 |

诊断 `values` 使用字符串键值，包含 `method`，正常配准时另带以上统计量和最近一次成功时间 `last_accepted_ns`，不可用字段省略。接受仅表示通过本算法门限，仍有可能匹配到重复场景。

| 原生返回码 | Python 状态 | 诊断 | 触发条件 |
| ---: | --- | --- | --- |
| 0 | `accepted` | OK | 通过算法和公共检查 |
| 1 | `insufficient_points` | WARN | 扫描点数或降采样后点数不足 |
| 2 | `not_converged` | WARN | 未收敛或 NDT 迭代超限 |
| 3 | `no_support` | WARN | 内点不足或 NDT 无有效匹配得分 |
| 4 | `invalid_solution` | WARN | 非有限结果或旋转无效 |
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

## 6. 构建与运行

在 Jazzy 容器的 `/workspace` 根目录执行。已有工作区用 `--skip-existing` 补齐新增库，新环境另按[第三方说明](../src/third_party/README.md)初始化 FAST-LIO2 子模块。

```bash
source /opt/ros/jazzy/setup.bash
vcs import src/third_party --skip-existing < src/third_party/third_party.repos
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_* --packages-up-to navlab_localization
source install/local_setup.bash
```

打开根菜单第 5 项，或运行以下命令。在线模式只启动定位节点，需另行提供第 2 节的前端话题。根脚本统一使用 `NAVLAB_DOMAIN_ID`，默认 168。若前端没有通过根脚本启动，先将 `NAVLAB_DOMAIN_ID` 设为该前端的 `ROS_DOMAIN_ID`。若直接使用 `ros2 run navlab_localization localization_node` 或 `ros2 topic echo`，同样要在对应终端设置匹配的 `ROS_DOMAIN_ID`。

以下单位初值仅适用于地图与当前里程计原点、朝向一致的情况。

```bash
./navlab.sh localize --ros-args \
  -p map_id:=building_full/v001 -p method:=gicp \
  -p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]" \
  -p update_hz:=1.0
```

### 离线接口

[回放入口](../src/navlab_localization/benchmark/run.py)共用同一套适配器。当前评分实验假定同一起点和朝向，初始修正量为单位阵。真值仅在父进程评分时使用。每种方法单独启动进程，拒绝时仍用旧修正量推算全频轨迹，并在日志中标记。

| 输入或产物 | 定义 |
| --- | --- |
| `map`、`query`、`output` | 地图版本、独立前端归档、新输出目录。评分需要建图来源目录及查询归档各自的 `ground_truth.tum` |
| `--methods`、`--stride`、`--config` | 默认依次运行 gicp、vgicp、ndt。命令行默认每 10 帧配准，须为归档间隔的正整数倍。菜单若不能整除则沿用归档间隔。配置同在线参数 |
| `truth.tum`、`lio.tum`、`<方法>.tum` | 同一时间序列上的地图系真值、原始里程计、修正轨迹。列为秒、xyz、xyzw |
| `<方法>.txt` | 逐次更新的时间戳 ns、是否接受 0/1、墙钟 ms、进程 CPU ms、峰值 RSS KiB、修正量 xyz xyzw |
| `<方法>.jsonl` | 每次更新的 stamp_ns、status、iterations、inliers、score |
| `results.json` | 地图版本和哈希、查询来源、参数、帧数、误差、耗时与内存统计 |

```bash
query=data/mapping/building_full_03/20261227_083143_812205/frontend
out=data/localization/replay_03
./navlab.sh localize --replay building_full/v001 "$query" "$out" --methods gicp vgicp ndt
python3 src/navlab_localization/benchmark/plot.py "$out"
```

### 接口测试

[单元测试](../src/navlab_localization/test/test_registration.py)覆盖坐标变换、拒绝回退、无效输入、三种原生适配器与资源释放。[ROS 2 测试](../src/navlab_localization/test/ros_smoke.py)通过根脚本启动节点。使用上例同起点归档的首帧，给初始修正量加入 0.5 m 平移和 5° 偏航，发送错时、正常、间隔内、地图外和恢复样本。检查地图系位姿与 TF 合成结果一致，并验证首帧相对同起点里程计的偏差小于 0.1 m 和 1°。该阈值仅用于此测试。选择空闲隔离域，不要与真实系统共用。

```bash
python3 -m unittest discover -s src/navlab_localization/test -v
ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 src/navlab_localization/test/ros_smoke.py building_full/v001 "$query"
```
