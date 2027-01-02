# 前向雷达上下楼录包与踩坑记录

2026-12-30 · BuildingFull · NavLab `ee3ba57` 加[本次实验脚本](../../../experiments/forward_lidar/) · ROS 2 Jazzy · Gazebo Sim 8.11.0

[多帧融合与楼梯板底误判](fusion.md) · [倒装高度与后端对比](height.md) · [0.70 m 历史数据索引](mount_archive_v1.csv) · [竖装后端复核](backend.md) · [倒装对照](inverted.md) · [30°、45° 斜装](tilt.md)

## 录包命名

**回放已有包**　进入 **2 建图 → 1 离线建图 → 数据包**，按完整目录名选择。列表编号随本机数据变化。表中帧数是录包的 `/lidar/points` 消息数，包含前端初始化用的帧。

**生成新包**　建议按[本地复现指南](../../recording.md)准备模型，运行 `./navlab.sh record-preset --list` 查看预设。手动录包时，名称只决定保存到哪里，写成 `north` 或 `inverted` 不会改变航线或安装角。

| 采集入口 | 路线 | 安装角和高度 | 方向与 IMU |
| --- | --- | --- | --- |
| [根菜单 1 → 5 按预设自动录包](../../recording.md) | 北线或南线 | 按下表预设选择 | 自动录制并核验，固定 `noisy` |
| [根菜单 1 → 1、2、3 手动采集](../../workflows.md#采集录包) | [南线](../../../src/navlab_simulation/config/waypoints.yaml)，穿过第一座拱门后绕到南侧圆柱区 | 当前模型倒装 180°，0.50 m | 默认航点从室外上四楼。启动时选 `noisy` 或 `ideal` |
| [独立录制脚本](../../../experiments/forward_lidar/record.py) | [北线](../../../experiments/forward_lidar/north.yaml)，从第一座拱门北侧绕过，再穿第二、三座拱门 | `--pitch-deg` 可选 30、45、90、180，`--height-m` 可选 0.50、0.70。默认 180°、0.50 m | 首个参数 `ascent` 上楼或 `descent` 下楼，固定 `noisy` |

角度绕机体 +Y 轴计算，高度指平地上扫描中心的标称离地距离。[北线航点文件](../../../experiments/forward_lidar/north.yaml)以 0.70 m 为基准，[脚本](../../../experiments/forward_lidar/route.py)按所选高度平移全部 Z，再根据方向排列航点。旧包回放沿用录制时的点云和 IMU，无需再次转轴。

### 北线录包与参数

下表的方向、角度、高度依次对应 `record.py` 和 `verify.py` 的方向参数、`--pitch-deg`、`--height-m`。补扫和逐层绕行需通过对应的 `record-preset` 预设选择航点，独立脚本默认只走原北线。所有北线包均使用带噪声 IMU。旧包名未写高度的五组均为 0.70 m。

| 自动录包预设 | 原始 rosbag 名称 | 方向 | 角度 | 高度 | 点云帧数 |
| --- | --- | --- | --- | --- | ---: |
| `north_inverted_50` | `building_full_north_inverted_h50cm_ascent_noisy` | `ascent` | 180° 倒装 | 0.50 m | [2,094](inverted_h50cm.json) |
| `north_inverted_70` | `building_full_north_inverted_ascent_noisy` | `ascent` | 180° 倒装 | 0.70 m | [2,096](inverted.json) |
| `north_forward_up` | `building_full_north_vertical_forward_ascent_noisy` | `ascent` | 90° 竖装向前 | 0.70 m | [2,370](ascent.json) |
| `north_forward_down` | `building_full_north_vertical_forward_descent_noisy` | `descent` | 90° 竖装向前 | 0.70 m | [2,106](descent.json) |
| `north_tilt30` | `building_full_north_tilt30deg_ascent_noisy` | `ascent` | 30° 前倾 | 0.70 m | [2,103](tilt30deg.json) |
| `north_tilt45` | `building_full_north_tilt45deg_ascent_noisy` | `ascent` | 45° 前倾 | 0.70 m | [2,100](tilt45deg.json) |
| [`north_survey_50`](../../../experiments/forward_lidar/north_survey.yaml) | `building_full_north_survey_inverted_h50cm_ascent_noisy` | `ascent` | 180° 倒装 | 0.50 m | [2,537](../auto_floors/survey.json) |
| [`north_loops_50`](../../../experiments/forward_lidar/north_loops.yaml) | `building_full_north_loops_inverted_h50cm_ascent_noisy` | `ascent` | 180° 倒装 | 0.50 m | [2,757](../auto_floors/loops.json) |

重录[楼梯复核手册](fusion.md)的北线倒装 0.50 m 组可执行 `./navlab.sh record-preset north_inverted_50`。如需自定义输出目录，在已构建并加载工作区的 Jazzy 开发容器内，从仓库根目录执行。需要 BuildingFull 资源、GPU 渲染环境、空闲 ROS 域及两个未使用的输出目录。脚本会启动仿真、录制和巡航，不需要另外启动根菜单的三个终端。

```bash
export ROS_DOMAIN_ID=171
name=building_full_north_inverted_h50cm_ascent_noisy_repeat
work="data/north/$name"
python3 experiments/forward_lidar/record.py ascent "bags/$name" "$work" --pitch-deg 180 --height-m 0.50 &&
python3 experiments/forward_lidar/verify.py ascent "bags/$name" "$work/result.json" --pitch-deg 180 --height-m 0.50
```

### 南线历史录包

以下三组均为水平正装 0°、离地 0.70 m。当前默认场景已改成倒装 0.50 m。预设能复录旧 04 的水平安装。要核对历史统计，请回放对应原包。

| 自动录包预设 | 原始 rosbag 名称 | 旧名 | 行程与 IMU | 点云帧数 |
| --- | --- | --- | --- | ---: |
| `south_upright_70` | `building_full_south_upright_ascent_noisy` | `building_full_04` | 室外上四楼，带噪声。历史建图基准 | 2,753 |
| 无，仅历史回放 | `building_full_south_upright_ascent_ideal` | `building_full_03` | 室外上四楼，理想 IMU，有缺样。历史定位查询 | 2,746 |
| `south_short` | `building_full_south_upright_short_noisy` | `building_full_04_short` | 室外前七个航点，带噪声，无楼梯 | 679 |

北线各组地图按包名保存到 `maps/<包名>/v001/`。南线旧 04 的定位地图沿用 `maps/building_full/v001/`。当前预设 `south_inverted_50` 对应南线倒装 0.50 m。手动另录时可按 `building_full_south_inverted_h50cm_ascent_noisy_repeat` 命名，这是示例名，需先录制才会出现在列表中。

旧目录名为本机相对软链接。MCAP 改文件名，保留原始内容和 inode，同步修改 metadata.yaml 的两处文件引用。直接指定旧 MCAP 文件名的命令需要改用正式文件名。建议向 ROS 传入包目录。菜单隐藏重复别名。历史元数据备份和检查输出在 `data/north/legacy/`。MCAP 文件名末尾的 `_0` 是 rosbag2 的分片序号。

## 采集与踩坑

下文的“北线上楼”和“北线下楼”专指上表的两份 `vertical_forward` 包，均为 **90° 竖装向前、0.70 m**。旧 03、04 见[南线历史录包](#南线历史录包)。

- **踏板两面会混在一起。** [旧包回波追溯](../traversability_04/stair_audit/README.md)中，三楼到四楼原路径中心区抽查的 100 个位置都用了从下方扫到的点。底面比踏面低约 5 cm，前端高度偏高约 5 cm。仅看路径高度和点云密度会误判。全量 HBA 也没有补齐前两段。
- **安装角和载体俯仰分开。** 原雷达向下只扫 7°，巡航上楼时载体还会抬头。这组竖装实验只把雷达和外壳绕载体 +Y 轴旋转 +90°，顶面朝 +X，扫描原点不变。载体、航点控制与带噪声 IMU 仍按原模型运行。此时正前方轴线也有盲区，原始扫描仰角上限 52° 对应离前轴至少 38°。仿真使用规则采样，不能直接推出真机效果。
- **不要只改 frame_id。** 桥接到实验内部的 `/forward/points` 后，[转轴脚本](../../../experiments/forward_lidar/points.py)将传感器系 (x, y, z) 转为 (z, y, −x)。包内 `/lidar/points` 和 `/lidar/imu` 都用载体系 `lidar_link`。保留扫描时间，不对 IMU 重复旋转。读取时也不要再加 90° 外参。
- **先启动录制，再启动巡航。** 首次上楼在等待尚未发布的 `/cmd_vel`，发了一条零速度指令后启动，开头多约 30 秒静止数据。下楼时改成先确认传感器、时钟、真值与 TF 已订阅且点云在写盘，再启动巡航并确认控制话题。比较两包时按轨迹位置或消息头对齐。
- **单独录下楼。** [北线](../../../experiments/forward_lidar/north.yaml)共 43 个航点。上楼从 (−26, 6, 0.70) m 出发，下楼在四楼 (15, −4.5, 5.14) m 重启仿真，航点倒序，初始航向沿首段。两次均保留终点静止期。真值控制的无重力载体只用于采集，不验证四足落脚、避障或自主规划。

## IMU 复核

用[时序检查](../../../src/navlab_simulation/test/check_bag.py)逐条检查消息头，再用[峰值脚本](../../../experiments/forward_lidar/peaks.py)检查六轴有限值、相邻向量差与模长。将 50 Hz 真值四元数对齐符号、线性插值并归一化到 IMU 时刻，扣除机体系重力投影。相邻变化是两个读数的向量差模长，不能直接当作加速度峰值。

| 录包 | IMU 条数 | 最大间隔 ms | 去重力峰值 m/s² | 角速度峰值 rad/s | 相邻加速度最大变化 m/s² |
| --- | ---: | ---: | ---: | ---: | ---: |
| 旧 ideal | 54,919 | 10 | 0.6003 | 1.0000 | 0.7200 |
| 旧 noisy 全程 | 55,066 | 5 | 0.6392 | 1.0029 | 0.7523 |
| 旧 noisy 短程 | 13,581 | 5 | 0.6393 | 1.0024 | 0.3930 |
| 北线 90° 上楼 | 47,420 | 5 | 0.6358 | 1.0028 | 0.7574 |
| 北线 90° 下楼 | 42,119 | 5 | 0.6397 | 1.0031 | 0.7433 |

**后续选包要求带噪声。** 偶发缺样记录发生时刻和影响。03 在 274.330 至 274.340 s 间少一个 IMU 样本，时钟在 144.227 至 144.229 s 间少一条。它在 216.005 s 的相邻读数变化为 0.7200 m/s²，04 在 223.155 s 也有 0.7523 m/s²。03 去重力后的峰值接近载体 0.6 m/s² 限幅。历史上记录启停尖峰的是 [02](../../mapping_experiments.md#历史数据与短测)。03 为理想 IMU，只保留作[历史跨趟定位复现](../localization_03/README.md)。本次楼梯对照仅用旧 04 全程包。

北线两包都通过完整时序检查，点云、IMU、真值与时钟均无缺样，4,476 帧点云都有同戳 IMU 和真值。带噪声配置每轴标准差分别为 0.00980665 m/s² 和 0.000785398 rad/s。经真值确认首尾各 1.5 s 静止，实测如下。

| 方向 | 加速度 Z 均值 m/s² | 加速度三轴标准差范围 m/s² | 角速度三轴标准差范围 rad/s |
| --- | ---: | ---: | ---: |
| [上楼](ascent.json) | 9.8097 | 0.00938～0.00987 | 0.000797～0.000806 |
| [下楼](descent.json) | 9.8100 | 0.00959～0.01020 | 0.000766～0.000801 |

[离线核查](../../../experiments/forward_lidar/verify.py)另将真值轨迹作中心差分，加入重力投影后对比同戳六轴值。JSON 的 mean、std 为静止段统计，rmse 为全程真值内部时刻的差分残差，peak_abs 为整包各轴绝对峰值。数组先列加速度 XYZ，再列角速度 XYZ。差分和 IMU 插件的取样窗口不同，残差也包含动态时延。

## 踏面覆盖

按同戳仿真真值将扫描转到建筑坐标，在[原有采样框](../../../experiments/traversability/audit.py)内要求传感器位置高于回波，且回波距参考踏面不超过 2.5 cm。每级中心区 1.6 × 0.5 m，切成 80 个 10 cm 方格，多帧重复命中只计一次。旧包使用[已提取的原始回波](../../../experiments/traversability/echoes.py)。所有数据按楼层由低到高列出。

| 录包 | 一至二楼 | 二至三楼 | 三至四楼 |
| --- | ---: | ---: | ---: |
| 南线正装上楼，原 04 | 384 / 800 | 295 / 880 | 413 / 800 |
| 北线竖装上楼 | 800 / 800 | 880 / 880 | 800 / 800 |
| 北线竖装下楼 | 800 / 800 | 880 / 880 | 800 / 800 |

两个新包在三段采样区都看到了踏面。统计使用全程累积的原始回波，不能推断每帧都可见、建图后每格都有支撑或规划一定成功。新旧录包同时改变安装方式和路线，不能把全部差异归于一个变量。

## Point-LIO 地图与坐标

两张地图分别保存为 `maps/<录包正式目录名>/v001/map.pcd`。对应 `run.json` 含来源、边界及 SHA-256。完整回放、前端独立建图，地图体素 5 cm，归档间隔 1。各自首帧初始化，其余帧全部入图。按首个共同位姿对齐真值，未做后端校正。

| 方向 | 时长 s | 行程 m | 入图帧 | 地图点数 | 位置 RMSE m | 最大位置误差 m | 终点误差 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 上楼 | 237.109 | 164.31 | 2,369 | 2,092,372 | 0.463 | 0.849 | 0.224 |
| 下楼 | 210.606 | 164.24 | 2,105 | 1,833,267 | 0.474 | 1.076 | 0.478 |

上楼运行目录为 `data/mapping/building_full_north_vertical_forward_ascent_noisy/20261230_090815_119461/`，下楼为 `data/mapping/building_full_north_vertical_forward_descent_noisy/20261230_090826_224009/`。评分见各自的 `evaluation/front/evaluation.json`。保留历史地图 `building_full/v001` 及原始元数据。

雷达原生 +Z 指向载体 +X。点云在录制前已转轴，IMU 插件直接在载体系生成六轴测量。Point-LIO 的位姿给出 `base_link` 在各自 `odom` 中的位置和姿态，姿态用四元数表示。真值给出载体在仿真世界中的位姿。两个独立建图原点及初始航向不同，叠图前需配准或利用初始真值位姿对齐。

上楼从 1.7 至 34.3 s 的起步直行段，Point-LIO 的位置变化约为 (+2.041, +0.002, −0.0002) m。同期世界系位移约为 (+0.519, +1.973, 0) m。下楼从 3.8 至 9.3 s 初始面向世界 −X，Point-LIO 的 X 仍增加 2.049 m。若真机将整套雷达和内置 IMU 一起旋转，需要同时处理原生点云、惯性测量与机体的外参。发布静态 TF 不会自动改写消息中的数值。

## 复现

只需重录两趟时，可用 `./navlab.sh record-preset north_forward_up north_forward_down`。下方脚本还会建图和导出，请在已构建并加载工作区的 Jazzy 开发容器根目录运行。需要本机 BuildingFull 资源和 GPU 渲染环境。示例用新名称避免覆盖旧数据。独立实验固定使用 noisy。仿真及建图 launch 现在也默认 noisy，显式 ideal 仅用于对照。

```bash
set -e
export ROS_DOMAIN_ID=171 NAVLAB_DOMAIN_ID=171 OPENBLAS_NUM_THREADS=1
for direction in ascent descent; do
    name="building_full_north_vertical_forward_${direction}_noisy_repeat"
    work="data/north/$name"
    python3 experiments/forward_lidar/record.py "$direction" "bags/$name" "$work" --pitch-deg 90 --height-m 0.70
    python3 experiments/forward_lidar/verify.py "$direction" "bags/$name" "$work/result.json" --pitch-deg 90 --height-m 0.70
    python3 experiments/forward_lidar/peaks.py "bags/$name"
    ./navlab.sh mapping --bag "$name" --frontend pointlio --stride 1
    ./navlab.sh maps export data/mapping/"$name"/*/frontend "$name"
    ./navlab.sh maps check "$name"
done
```

## 室外到各层的离线规划复查

后续使用[同一张上楼地图进行往返规划和机身硬约束复核](body.md)。以下 v1、v2 保留两次采集的独立测量。

2026-12-30 · 独立复查 v1 · 两张北线 Point-LIO v001 地图分别按首个共同真值位姿做一次刚体对齐，平移到旧 04 初始雷达系。保留全程漂移。使用[原 PCT Building 参数和 A*](../traversability_04/README.md)，保持网格中心不变，按输入范围扩展网格边界。分辨率 0.10 m，端点高度容差 0.10 m，代价上限 20。地图独立搜索，未融合。真值用于坐标对齐与事后核查。

- **固定请求。** 沿用[原请求坐标](../../../experiments/traversability/routes.py)。室外起点 (0.05, 0.05, −0.67) m 在两图的候选高度分别约 −0.558 和 −0.393 m，均超出容差，上楼图此处代价也达到 50。上楼图的一楼入口及二至四楼目标有效，相邻层双向有解。下楼图仅四楼目标通过端点检查。
- **另选邻近端点。** 仅对无效端点在水平 1.5 m、高差 0.35 m 内选低代价格，按水平距离加 0.1 倍绝对高差排序。该步骤只用于诊断连通性。上楼图仅将室外起点水平移动约 0.55 m。下楼图调整了室外及一至三楼端点，其中室外起点比请求高约 0.28 m。没有修改搜索阈值。每层只测试一个代表位置，一楼为楼梯入口。

| 采集方向 | 室外至入口 | 室外至二楼 | 室外至三楼 | 室外至四楼 | 四楼回室外 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 上楼 | 33.11 m | 46.28 m | 86.97 m | 114.43 m | 114.47 m |
| 下楼 | 34.38 m | 47.74 m | 87.00 m | 116.14 m | 115.87 m |

两条室外至四楼路径均经过三段楼梯中部，路径上最大相邻高度差分别为 14.06 和 14.70 cm。按[场景圆柱复核方法](../../../experiments/traversability/audit.py)，扣除假设机身半径 0.30 m 后，最近的 cylinder_08 余量分别约为 +30.4 和 −1.7 cm。下楼图的候选路径按此对齐会与圆柱重叠。这个估算受漂移、对齐方法和机身模型影响，未验证其余障碍、落足、在线定位或闭环执行。

本机 `data/north/planning/` 保留 query.py、check.py 和每图的 result.json、grid.npz、路径 CSV。结果中 0 代表室外，1 代表一楼入口，2 至 4 代表各层目标。fixed 为原请求，near 为邻近端点对照。版本和依赖同[旧包实验](../traversability_04/README.md#复现)。复测请复制脚本到新目录运行，保留已有输出。

## 上下行路径代价

2026-12-30 · 独立复查 v2 · NavLab `ee3ba57` 加本次实验脚本。使用上节两张北线地图和各自的 near 端点。用原 A* 重放室外至四楼及反向，保留搜索实际使用的层号。四条路径的 XYZ 与已有 CSV 在原有六位小数精度下一致。按各楼梯首个参考踏面为纵向零点，由低往高截取 −0.55 至 8.95 m，横向距参考中线小于 1.42 m，与参考坡线高度差小于 0.39 m。每个梯段每条路径各 95 格。

![四条双向路径按楼梯位置对齐后的逐格代价](stair_costs.png)

[分段数值](stair_costs.csv)中 flight 取低楼层编号。上楼采集图的楼梯路径格平均代价为上行 14.19、下行 15.87，下楼采集图分别为 11.38、14.59。用原 GPU 层析流程重算，半精度代价与地面数组均与存档逐格一致。四趟共有 388 个楼梯路径格次达到 20，均由同一切片中距离 0.50 m 的代价 50 格按 0.4 权重膨胀得到。各趟均无超出 20 的路径格。同一张图的静态代价不随方向变化，往返可能走不同格子或切片。

**栅格代价与 A* 累计代价不同。** 本次使用的上游 `a_star_search.cc` 对普通格只拒绝大于 20 的值。附加惩罚按 0.2 乘目标格代价，结果小于 5 时归零。四条路径的附加惩罚均为零。搜索累计值来自离散位置步长（含量化高度），不代表耗能或实际安全余量。下楼采集图在 cylinder_08 附近的最近路径格代价为 20，按场景对齐计算中心距 70.25 cm，减圆柱半径 42 cm 和假设机身半径 30 cm 后为 −1.75 cm。负号代表模型轮廓重叠，尚无实际碰撞测试。

本机 `data/north/costs/` 中 replay.py、trace.py、plot.py 依次完成搜索复查、膨胀来源核对和画图。保留 results.json 与逐点 CSV。源数据和依赖同 v1，trace.py 需要 NVIDIA GPU。复查时将这三个脚本复制到新目录再运行。
