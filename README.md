<h1 align="center">
  <img src="docs/images/navlab.svg" alt="NavLab" width="288">
</h1>

<p align="center">
  <strong>English</strong> · <a href="README.zh-CN.md">简体中文</a><br>
  <em>Detailed guides, experiment reports, and the interactive menu are currently in Chinese.</em>
</p>

NavLab is a **ROS 2 platform for evaluating 3D LiDAR mapping and localization** in quadruped navigation research. Compare five SLAM pipelines on the same Gazebo recording, export a map, then measure localization accuracy on a separate run.

[Quick start](#quick-start) · [Record a building run](#record-a-building-run) · [SLAM benchmark](#slam-benchmark) · [Stair traversability](#stair-traversability) · [Documentation](#documentation) · [Acknowledgments](#acknowledgments)

[![Point-LIO map of BuildingFull, with the estimated trajectory in white winding past outdoor columns and up to the fourth floor](docs/images/pointlio_map_04.png)](docs/reports/backend_04/README.md#地图效果)

*The 226.12 m route starts outdoors and ends on the fourth floor. Colors indicate elevation. The white line shows the Point-LIO trajectory. This map uses the 275 scans selected for the benchmark rerun, before back-end optimization.*

## From mapping to navigation

| Stage | What you can run | Scope |
| --- | --- | --- |
| A · Data collection | Record and verify LiDAR, IMU and ground truth using [eleven Gazebo presets](docs/recording.md) with different routes, sensor orientations and mounting heights. | The waypoint follower uses simulation ground truth. Autonomous exploration and local obstacle avoidance are planned. |
| B · Offline mapping | Replay a bag, compare front ends, try [back-end optimization](docs/backend_design.md) or [point cloud fusion](docs/workflows.md#点云融合), and export a versioned 3D map. | The [benchmark](#slam-benchmark) measures both trajectory error and map overlap. |
| C · Localization | Load a map and feed timestamp-matched odometry and scans to [3D-BBS for initialization and GICP for tracking](docs/localization_interfaces.md). | Online localization and offline scoring are available. Automatic recovery after tracking loss is pending. |

**Global localization.** With the default settings, [32 of 35 stationary starts](docs/reports/bbs_initialization/README.md#接入后的冷启动) in BuildingFull met both error thresholds (position below 0.5 m and yaw below 5°). Three searches timed out. We observed no false accepts in this test.

**Continuous tracking.** In a separate test, we built the map with one recording and localized against it with a second recording of the same route. [GICP accepted all 275 updates](docs/reports/bbs_initialization/README.md#持续定位与接口回归) with a 3D position RMSE of **6.41 cm**.

**Planning.** [Automatic floor extraction](docs/reports/auto_floors/README.md) uses PCT to assess traversability on a saved point cloud. On the [latest north route](docs/reports/auto_floors/loops.md), all eight offline searches found paths across four floors. Height errors still exceeded 10 cm in six of ten reference regions on the last stair flight. A [single-floor Nav2 experiment](docs/reports/navigation_04/README.md) used a start position from the localization replay to plan a path to the entrance on a static grid. The grid came from a height projection of the point cloud. [Ground segmentation](docs/reports/ground_segmentation/README.md) and [label validation](src/navlab_perception/README.md) run separately.

The planner returns a path without issuing velocity commands. Online planning and motion control are still pending. Gazebo simulates a sensor rig with six degrees of freedom. Quadruped gait, stair climbing and navigation on physical hardware remain untested.

## Quick start

Build a map and localize in it using two small synthetic bags. This example runs without Gazebo or the building assets. If you already have recordings, skip to [Use your own bags](#use-your-own-bags). To explore the results without ROS 2, [download the interactive report](#explore-the-results).

```mermaid
flowchart LR
    A["Mapping bag · X motion"] --> B["Point-LIO mapping"]
    B --> C["Export 3D map v001"]
    D["Query bag · Y motion"] --> E["Point-LIO poses and scans"]
    C --> F["3D-BBS initialization and GICP tracking"]
    E --> F
    F --> G["Trajectory and errors"]
```

### 1. Set up the development container

The default [dev container](.devcontainer/devcontainer.json) uses Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. On the host, install Git, Docker with NVIDIA GPU support, X11 and VS Code with the Dev Containers extension. Run these commands on the host, skipping the clone if you already have a checkout.

```bash
git clone https://github.com/ChineseLJH/NavLab.git
cd NavLab
mkdir -p ~/Datasets
code .
```

In VS Code, run **Dev Containers: Reopen in Container**. Use **Dev Containers: Rebuild Container** when [upgrading an older environment](docs/workflows.md#开发环境与测试). In a Bash terminal **inside the container**, fetch the [pinned dependencies](src/third_party/README.md), build the workspace and run the tests. The first build needs internet access.

```bash
cd /workspace
vcs import src/third_party --skip-existing < src/third_party/third_party.repos
git -C src/third_party/FAST_LIO_ROS2 submodule update --init --recursive
./navlab.sh test
```

### 2. Generate two synthetic bags

Run steps 2–4 in **the same container terminal** so the `demo` variable stays set. Stop other simulations and replays in the same ROS domain first. The [generator](src/navlab_bringup/scripts/synthetic_bags.py) simulates two passes in front of three mutually perpendicular planes. The bags take about 3.4 MiB in total.

```bash
source /opt/ros/jazzy/setup.bash
demo=demo_$(date +%Y%m%d_%H%M%S)
python3 src/navlab_bringup/scripts/synthetic_bags.py "$demo"
./navlab.sh check-bag "bags/${demo}_map"
./navlab.sh check-bag "bags/${demo}_query"
```

Each bag contains 16 scans. Look for `exact scan stamps: 16/16` for the clock, IMU and ground truth in both checks. To repeat the demo, start here to generate a new name.

### 3. Build and export the map

```bash
./navlab.sh mapping --bag "${demo}_map" --frontend pointlio --stride 1
./navlab.sh maps export "data/mapping/${demo}_map"/*/frontend "$demo"
./navlab.sh maps check "$demo/v001"
```

When `maps check` prints `校验通过` (validation passed), the point cloud is at `maps/$demo/v001/map.pcd`. To inspect it, run `./navlab.sh maps view "$demo/v001"` and close RViz before continuing. Keep the mapping run directory. The evaluator reads ground truth from it in the next step.

### 4. Localize with the second bag

Run Point-LIO again to get a query trajectory and matching scans. The `--stride 1` option saves every matched pair. The localizer uses the map exported in step 3.

```bash
./navlab.sh mapping --bag "${demo}_query" --frontend pointlio --stride 1
./navlab.sh localize --replay "$demo/v001" "data/mapping/${demo}_query"/*/frontend \
  "data/localization/$demo" --methods gicp --stride 1
```

In `data/localization/$demo/`, check `updates` and `results.gicp.accepted` in `results.json`. In the reference run, the first scan initialized the pose and GICP accepted all 15 subsequent updates. Open `gicp.tum` for the trajectory in the map frame. If the status is `uninitialized`, check `gicp.jsonl` for the reason at each scan.

This example checks the data flow. For accuracy measurements, see the [BuildingFull localization tests](docs/reports/bbs_initialization/README.md).

## Record a building run

BuildingFull uses a [Gazebo scene](#gazebo-scene) from [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav). The repository excludes the scene assets and original bags. Keep the dev container running with GPU rendering available, then run the following **on the host** from the repository root.

```bash
./navlab.sh prepare-scene --download
./navlab.sh record-preset --list
./navlab.sh record-preset south_short
```

Start with `south_short`. It launches the simulation, records a short outdoor waypoint run and checks the bag. You can also select presets from menu **1 → 5**. After validation, copy the Point-LIO mapping command printed in the terminal.

To repeat the [stair fusion comparison](docs/reports/forward_lidar/fusion.md), run `./navlab.sh record-preset north_inverted_50 south_upright_70`. The two full bags take about 14 GiB together. Repeated recordings get unique names. Scan counts and noise vary between runs.

[Asset locations, read-only mounts and preset checks](docs/recording.md) · [Recording names used in earlier reports](docs/reports/forward_lidar/README.md#录包命名)

## Use your own bags

For the Point-LIO example, record synchronized LiDAR and IMU data in the same scene on two separate runs. Include ground truth for scoring. If possible, vary the query route to test localization away from the mapping trajectory.

Run `./navlab.sh` to open the Chinese-language menu. Use **1** for recording, **2** for mapping, **4** for map management and **5** for localization. **3** runs benchmarks separately.

| Step | Action | Check |
| --- | --- | --- |
| Record | [Prepare the scene](src/navlab_simulation/README.md#启动). In three terminals, start `./navlab.sh simulation imu_profile:=noisy`, `./navlab.sh record building_map` and `./navlab.sh follow` in that order. The default south route goes upstairs with the LiDAR inverted at 0.50 m. | Once the rig stops, end the recording before shutting down Gazebo. [Check the bag](docs/workflows.md#采集录包), restart the scene and record again as `building_query`. |
| Map | Choose **2 → 1**, `building_map`, Point-LIO, no back end, no refinement and the first point per voxel. | The terminal prints the `frontend/` directory to export. |
| Export | Choose **4 → 1**, select the run by bag name and timestamp, then export it as `building`. | Validate the new version in the map catalog. |
| Replay | Use **2 → 1** on `building_query` with archive stride 10. Under **5 → 2**, select the map version, query archive, GICP and 3D-BBS. | Inspect the [trajectory, errors and diagnostics](docs/workflows.md#离线复测). |

The `*` in the quick start assumes a single mapping run per bag. If there are several, use `./navlab.sh maps runs pointlio` and supply the full path to the intended run.

<details>
<summary>Live mapping, online localization, back-end optimization and batch benchmarks</summary>

Try [live mapping](docs/workflows.md#实时建图) on its own. For [online localization](docs/workflows.md#在线定位), start the localizer first, then supply front-end data from a second terminal in the same ROS domain. These commands assume you have exported `building/v001`.

```bash
# Live mapping. Shut down the simulation before testing localization.
./navlab.sh mapping --sim --frontend pointlio --rviz

# Online localization, terminal 1
./navlab.sh localize --ros-args -p map_id:=building/v001
# Terminal 2, once the localizer is ready
./navlab.sh mapping --bag building_query --mode realtime --frontend pointlio --rviz
```

For a full building run, preview the [RTAB-Map and HBA configuration](docs/workflows.md#后端准备), prepare dependencies on first use, then run the pipeline. When timestamps match across stages and ground truth, the run directory includes `evaluation/metrics.csv`.

```bash
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba --dry-run
./navlab.sh prepare-backend all
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba
```

To [benchmark all five pipelines](docs/backend_design.md#一次运行五条路线), also prepare GLIM GPU and KISS-SLAM. Reports go to `data/benchmarks/<batch>/reports/`. The short synthetic bags have too few keyframes for HBA.

```bash
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark bags/building_map
```

</details>

## SLAM benchmark

All five pipelines processed the same 2,753 scans from [run 04](docs/reports/forward_lidar/README.md#南线历史录包) (`building_full_south_upright_ascent_noisy`). The LiDAR was upright at 0.70 m on the south route.

- The [front-end comparison](docs/mapping_experiments.md#五个前端的整包测试) measured trajectory error at 2,743 shared timestamps and processing time per scan.
- The [back-end rerun](docs/reports/backend_04/README.md#统一批量入口复测) sampled every tenth shared timestamp. All 18 configurations used the same 275 scans for map reconstruction and scoring.

| Pipeline | Mapping back end | Optional HBA refinement |
| --- | --- | --- |
| FAST-LIO2, Point-LIO, DLIO | RTAB-Map | Front-end or back-end trajectory |
| GLIM | Native GPU global mapping | Globally optimized trajectory |
| KISS-ICP / KISS-SLAM | Native KISS-SLAM graph optimization | Graph-optimized trajectory |

<details>
<summary>All 18 results from the rerun</summary>

Each cell shows **3D position RMSE in cm (lower is better) / map F1 in % (higher is better)**. A dash marks an untested combination.

| Pipeline | Front end | Back end | Front end + HBA | Back end + HBA |
| --- | ---: | ---: | ---: | ---: |
| Point-LIO | 6.66 / 99.28 | 6.66 / 99.28 | 11.64 / 92.25 | 11.81 / 91.40 |
| FAST-LIO2 | 13.52 / 94.49 | 13.52 / 94.49 | 10.83 / 92.60 | 11.60 / 91.69 |
| DLIO | 14.25 / 78.60 | 14.25 / 78.60 | 12.29 / 87.44 | 12.35 / 87.99 |
| GLIM | 6.11 / 97.04 | 8.07 / 93.66 | — | 12.04 / 88.82 |
| KISS-SLAM | 178.51 / 55.91 | 178.51 / 55.91 | — | 172.14 / 51.04 |

None of the three RTAB-Map runs produced a loop closure. GLIM's position error decreased after optimization in the first benchmark and increased in the rerun. KISS-SLAM built a single submap and accepted no loop closures. See the [two-run comparison](docs/reports/backend_04/README.md) and [raw metrics](docs/reports/backend_04/source_run/metrics.csv).

</details>

**Does a more accurate trajectory give a better map?** In this rerun, applying HBA directly to FAST-LIO2 reduced position RMSE from 13.52 cm to 10.83 cm while map F1 fell from 94.49% to 92.60%. The [floor slices](docs/reports/backend_04/README.md#地图效果) show where to look for doubled walls and stair edges.

Map F1 measures overlap with a reference map built from the same scans at ground-truth poses, using a 10 cm distance threshold. Ground truth drives the simulation's waypoint follower and supports independent evaluation. The odometry and mapping algorithms receive no ground truth. These results cover a single simulated route.

### Explore the results

On GitHub, open the [rerun report](docs/reports/backend_04/source_run/index.html) or [original benchmark](docs/reports/backend_04/index.html), click **Download raw file**, then open the HTML locally in a browser. Switch floors and drag the timeline to compare trajectories, or inspect the [per-scan errors](docs/reports/backend_04/source_run/errors.csv). No ROS 2 installation is required.

## Stair traversability

**Does a path across a staircase follow the treads?** On [run 04](docs/reports/forward_lidar/fusion.md), all three fusion methods scored above 99% map F1, and PCT found paths in both directions between floors 3 and 4. Yet at [100 sampled positions on the multi-frame paths](docs/reports/forward_lidar/fusion.md#八路径实际取了哪一层), **86 heights came from the underside of a step**. We could not confirm that any of the other 14 came from the corresponding tread.

[![Cross-sections of step 3 showing the tread in blue and the underside in orange. Their vertical order reverses after mapping. Filtering removes most of the blue points.](docs/reports/forward_lidar/fusion_layers_en.svg)](docs/reports/forward_lidar/fusion.md#七换到水平安装再验一次)

*The first two panels show the [same 623 returns](docs/reports/forward_lidar/fusion_step.csv) projected with ground-truth poses and Point-LIO poses, respectively. The third shows the 293 returns retained by the near-range filter.*

The LiDAR saw the underside first and the tread from above about 52 seconds later. Pose errors placed the underside above the tread in the map. Filtering reduced the number of verified tread points in this sample from **254 to 9**. To investigate, keep the default first-point-per-voxel map as a baseline and [compare fusion settings](docs/workflows.md#点云融合) on the same archive of individual scans.

**Body clearance also matters.** [Run 04](docs/reports/traversability_04/README.md) yielded no path across the first two flights. On a [different map recorded with a vertical LiDAR at 0.70 m on the north route](docs/reports/forward_lidar/body.md#验证), the planner found paths up and down all three flights with the top of the body model 0.70 m above the ground. Raising the top to 0.92 m left all six searches without a path.

## Documentation

[Documentation index](docs/README.md) · [Experiment reports](docs/reports/README.md)

| Topic | Resources |
| --- | --- |
| System design | [Architecture](docs/architecture.md) · [Module inputs and outputs](docs/module_io.md) · [Localization interfaces](docs/localization_interfaces.md) |
| Running NavLab | [Command reference](docs/workflows.md) · [Scene and recording notes](docs/simulation_notes.md) · [Map archives](src/navlab_mapping/README.md) |
| Reproducing results | [Experiments](experiments/README.md) · [Evaluation methods](src/navlab_evaluation/README.md) · [Naming conventions](docs/development.md) |

## Acknowledgments

### Gazebo scene

Thanks to [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) for the 30 outdoor columns, three arches, walls, partitions, multi-story building and stairs. NavLab uses [Building.sdf](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf), the [building model](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building/model.sdf) and the [Building.dae mesh](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building.dae) from commit [`44eddc6`](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup).

NavLab packages the scene as `BuildingFull` and adds LiDAR, IMU, waypoint following and recording. The PCD maps in the reports come from processing the simulated recordings. See the [asset sources, license notes and setup instructions](docs/recording.md#开源仿真地图来源).

### Algorithms and tools

Thanks to the maintainers of [ROS 2](https://github.com/ros2/ros2), [Gazebo](https://github.com/gazebosim/gz-sim), [ros_gz](https://github.com/gazebosim/ros_gz) and the following projects.

| Use | Upstream projects and ports |
| --- | --- |
| Odometry and mapping | [Point-LIO](https://github.com/hku-mars/Point-LIO) and [dfloreaa ROS 2 port](https://github.com/dfloreaa/point_lio_ros2), [FAST-LIO](https://github.com/hku-mars/FAST_LIO) and [Ericsii ROS 2 port](https://github.com/Ericsii/FAST_LIO_ROS2), [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry), [KISS-ICP](https://github.com/PRBonn/kiss-icp), [GLIM](https://github.com/koide3/glim) |
| Optimization and mapping systems | [RTAB-Map](https://github.com/introlab/rtabmap), [HBA](https://github.com/hku-mars/HBA), [KISS-SLAM](https://github.com/PRBonn/kiss-slam), GLIM Global Mapping |
| Global localization and registration | [3D-BBS](https://github.com/KOKIAOKI/3d_bbs), [small_gicp](https://github.com/koide3/small_gicp), [ndt_omp](https://github.com/koide3/ndt_omp) |
| Standalone experiments | [Scan Context](https://github.com/gisbi-kim/scancontext) ([external comparison only](docs/reports/bbs_initialization/comparison/README.md)), [PCL](https://github.com/PointCloudLibrary/pcl), [Patchwork++](https://github.com/url-kaist/patchwork-plusplus), [CSF](https://github.com/jianboqi/CSF), [staircase_autonomy](https://github.com/Prassi07/staircase_autonomy), [Nav2](https://github.com/ros-navigation/navigation2), [PCT Planner](https://github.com/byangw/PCT_planner), [DFKI traversability_generator3d](https://github.com/dfki-ric/traversability_generator3d) |

The [integration notes](src/third_party/README.md) cover drivers, optional components and experimental dependencies. For versions, see the [workspace manifest](src/third_party/third_party.repos), [traversability manifest](experiments/traversability/sources.repos) and [segmentation requirements](experiments/ground_segmentation/requirements.txt).

## License

NavLab uses the [GNU General Public License v2.0](LICENSE). Third-party projects retain their respective copyrights and licenses.
