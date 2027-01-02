<h1 align="center">
  <img src="docs/images/navlab.svg" alt="NavLab" width="288">
</h1>

<p align="center">
  <strong>English</strong> · <a href="README.zh-CN.md">简体中文</a>
</p>

NavLab is a **ROS 2 testbed for quadruped navigation with 3D LiDAR**. Record a route in Gazebo, compare five SLAM pipelines on the same data, then export a 3D map and test localization on a separate run. Current planning experiments use saved maps.

[English guides](docs/en/README.md) · [Quick start](#quick-start) · [Record a building run](#record-a-building-run) · [SLAM benchmark](#slam-benchmark) · [Localization and planning](#from-mapping-to-navigation) · [Acknowledgments](#acknowledgments)

[![Point-LIO map of BuildingFull, with the estimated trajectory in white winding past outdoor columns and up to the fourth floor](docs/images/pointlio_map_04.png)](docs/en/results.md#back-end-comparison)

*The 226.12 m route starts outdoors and ends on the fourth floor. Colors indicate elevation. The white line shows the Point-LIO trajectory. This map uses the 275 scans selected for the benchmark rerun, before back-end optimization.*

## From mapping to navigation

| Stage | What you can run | Scope |
| --- | --- | --- |
| A · Data collection | Record and verify LiDAR, IMU and ground truth using [eleven Gazebo presets](docs/en/recording.md) with different routes, sensor orientations and mounting heights. | The waypoint follower uses simulation ground truth. Autonomous exploration and local obstacle avoidance are planned. |
| B · Offline mapping | Replay a bag, compare front ends, try [back-end optimization](docs/en/workflows.md#back-ends-and-benchmarks) or [point cloud fusion](docs/en/workflows.md#compare-fusion-settings), and export a versioned 3D map. | The [benchmark](#slam-benchmark) measures both trajectory error and map overlap. |
| C · Localization | Load a map and feed timestamp-matched odometry and scans to [3D-BBS for initialization and GICP for tracking](docs/en/architecture.md#initialization-and-tracking). | Online localization and offline scoring are available. Automatic recovery after tracking loss is pending. |

**Global localization.** With the default settings, [32 of 35 stationary starts](docs/en/results.md#global-initialization) in BuildingFull met both error thresholds (position below 0.5 m and yaw below 5°). Three searches timed out. We observed no false accepts in this test.

**Continuous tracking.** In a separate test, we built the map with one recording and localized against it with a second recording of the same route. [GICP accepted all 275 updates](docs/en/results.md#continuous-tracking) with a 3D position RMSE of **6.41 cm**.

**Planning.** [Nav2](docs/en/results.md#single-floor-planning) planned a path to the entrance from a recorded localization estimate on a single floor. [PCT](docs/en/stairs.md#automatic-floor-extraction) extracted four floor candidates and found paths in both directions between the first and fourth floors on the north loops map. [Ground segmentation](docs/en/results.md#ground-labels) runs separately. A separate [stair clearance check](docs/reports/stair_body/README.md) compares LiDAR returns with the building mesh using an assumed cylinder. The Gazebo carrier has no physical torso.

Both experiments return static paths. The [closed-loop runner](experiments/navigation/closed_loop.sh) defaults to Constrained Smoother, clearance checks and MPPI Omni for both outdoor and multi-floor trials. A [separate online trial (Chinese)](docs/reports/tower/README.md) used live localization to follow the PCT route from outside to the fourth-floor hall, commanding vertical motion on the free-floating rig. The [search and control comparison (Chinese)](docs/reports/search/README.md) tests A* against Dijkstra and adds segment-wise Constrained Smoother and MPPI to the tower trial. A separate [closed-loop trial](docs/en/architecture.md#platform-control) used live LiDAR to reroute around a newly added box and stopped 6.6 cm from its goal. A [follow-up comparison in Chinese](docs/reports/mppi/README.md) tested path smoothing and Nav2 MPPI Omni with the same simulated platform. The [Gazebo platform interface](docs/en/architecture.md#platform-control) accepts planar velocity commands and reports applied velocity and command status in a separate test. Gazebo simulates a six-degree-of-freedom sensor rig. Quadruped gait, stair climbing and navigation on physical hardware remain untested.

## Quick start

The menu and CLI follow your system locale. Run `./navlab.sh --lang en` for the English menu or set `export NAVLAB_LANG=en` for all commands in this terminal.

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

In VS Code, run **Dev Containers: Reopen in Container**. Use **Dev Containers: Rebuild Container** when [upgrading an older environment](docs/en/workflows.md#environment). In a Bash terminal **inside the container**, fetch the [pinned dependencies](src/third_party/third_party.repos), build the workspace and run the tests. The first build needs internet access.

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

When `maps check` prints `Verification passed`, the point cloud is at `maps/$demo/v001/map.pcd`. To inspect it, run `./navlab.sh maps view "$demo/v001"` and close RViz before continuing. Keep the mapping run directory. The evaluator reads ground truth from it in the next step.

### 4. Localize with the second bag

Run Point-LIO again to get a query trajectory and matching scans. The `--stride 1` option saves every matched pair. The localizer uses the map exported in step 3.

```bash
./navlab.sh mapping --bag "${demo}_query" --frontend pointlio --stride 1
./navlab.sh localize --replay "$demo/v001" "data/mapping/${demo}_query"/*/frontend \
  "data/localization/$demo" --methods gicp --stride 1
```

In `data/localization/$demo/`, check `updates` and `results.gicp.accepted` in `results.json`. In the reference run, the first scan initialized the pose and GICP accepted all 15 subsequent updates. Open `gicp.tum` for the trajectory in the map frame. If the status is `uninitialized`, check `gicp.jsonl` for the reason at each scan.

This example checks the data flow. For accuracy measurements, see the [BuildingFull localization tests](docs/en/results.md#global-initialization).

## Record a building run

BuildingFull uses a [Gazebo scene](#gazebo-scene) from [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav). The repository excludes the scene assets and original bags. Keep the dev container running with GPU rendering available, then run the following **on the host** from the repository root.

```bash
./navlab.sh prepare-scene --download
./navlab.sh record-preset --list
./navlab.sh record-preset south_short
```

Start with `south_short`. It launches the simulation, records a short outdoor waypoint run and checks the bag. You can also select presets from menu **1 → 5**. After validation, copy the Point-LIO mapping command printed in the terminal.

To repeat the [stair fusion comparison](docs/en/stairs.md), run `./navlab.sh record-preset north_inverted_50 south_upright_70`. The two full bags take about 14 GiB together. Repeated recordings get unique names. Scan counts and noise vary between runs.

[Asset locations, read-only mounts and preset checks](docs/en/recording.md) · [Recording names used in earlier reports](docs/en/recording.md#match-the-published-runs)

## Use your own bags

For a menu-free workflow, follow the [command guide](docs/en/workflows.md#map-a-bag) from recording to replay. The table below gives the equivalent menu sequence for NavLab simulation bags.

For the Point-LIO example, record synchronized LiDAR and IMU data in the same scene on two separate runs. Include ground truth for scoring. If possible, vary the query route to test localization away from the mapping trajectory.

Run `./navlab.sh` to open the menu. Use **1** for recording, **2** for mapping, **4** for map management and **5** for localization. **3** runs benchmarks separately.

| Step | Action | Check |
| --- | --- | --- |
| Record | [Prepare the scene](docs/en/recording.md#prepare-the-scene). In three terminals, start `./navlab.sh simulation imu_profile:=noisy`, `./navlab.sh record building_map` and `./navlab.sh follow` in that order. The default south route goes upstairs with the LiDAR inverted at 0.50 m. | Once the rig stops, end the recording before shutting down Gazebo. [Check the bag](docs/en/recording.md#verify-the-output), restart the scene and record again as `building_query`. |
| Map | Choose **2 → 1**, `building_map`, Point-LIO, no back end, no refinement and the first point per voxel. | The terminal prints the `frontend/` directory to export. |
| Export | Choose **4 → 1**, select the run by bag name and timestamp, then export it as `building`. | Validate the new version in the map catalog. |
| Replay | Use **2 → 1** on `building_query` with archive stride 10. Under **5 → 2**, select the map version, query archive, GICP and 3D-BBS. | Inspect the [trajectory, errors and diagnostics](docs/en/workflows.md#offline-localization). |

The `*` in the quick start assumes a single mapping run per bag. If there are several, use `./navlab.sh maps runs pointlio` and supply the full path to the intended run.

<details>
<summary>Live mapping, online localization, back-end optimization and batch benchmarks</summary>

Try [live mapping](docs/en/workflows.md#online-localization) on its own. For [online localization](docs/en/workflows.md#online-localization), start the localizer first, then supply front-end data from a second terminal in the same ROS domain. These commands assume you have exported `building/v001`.

```bash
# Live mapping. Shut down the simulation before testing localization.
./navlab.sh mapping --sim --frontend pointlio --rviz

# Online localization, terminal 1
./navlab.sh localize --ros-args -p map_id:=building/v001
# Terminal 2, once the localizer is ready
./navlab.sh mapping --bag building_query --mode realtime --frontend pointlio --rviz
```

For a full building run, preview the [RTAB-Map and HBA configuration](docs/en/workflows.md#back-ends-and-benchmarks), prepare dependencies on first use, then run the pipeline. When timestamps match across stages and ground truth, the run directory includes `evaluation/metrics.csv`.

```bash
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba --dry-run
./navlab.sh prepare-backend all
./navlab.sh mapping --bag building_map --frontend pointlio --backend rtabmap --refine hba
```

To [benchmark all five pipelines](docs/en/workflows.md#back-ends-and-benchmarks), also prepare GLIM GPU and KISS-SLAM. Reports go to `data/benchmarks/<batch>/reports/`. The short synthetic bags have too few keyframes for HBA.

```bash
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark bags/building_map
```

</details>

## SLAM benchmark

All five pipelines processed the same 2,753 scans from [run 04](docs/en/recording.md#match-the-published-runs) (`building_full_south_upright_ascent_noisy`). The LiDAR was upright at 0.70 m on the south route.

- The [front-end comparison](docs/en/results.md#front-end-odometry) measured trajectory error at 2,743 shared timestamps and processing time per scan.
- The [back-end rerun](docs/en/results.md#back-end-comparison) sampled every tenth shared timestamp. All 18 configurations used the same 275 scans for map reconstruction and scoring.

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

None of the three RTAB-Map runs produced a loop closure. GLIM's position error decreased after optimization in the first benchmark and increased in the rerun. KISS-SLAM built a single submap and accepted no loop closures. See the [two-run comparison](docs/en/results.md#repeatability) and [raw metrics](docs/reports/backend_04/source_run/metrics.csv).

</details>

**Does a more accurate trajectory give a better map?** In this rerun, applying HBA directly to FAST-LIO2 reduced position RMSE from 13.52 cm to 10.83 cm while map F1 fell from 94.49% to 92.60%. The [floor slices](docs/en/benchmark.html) show where to look for doubled walls and stair edges.

Map F1 measures overlap with a reference map built from the same scans at ground-truth poses, using a 10 cm distance threshold. Ground truth drives the simulation's waypoint follower and supports independent evaluation. The odometry and mapping algorithms receive no ground truth. These results cover a single simulated route.

### Explore the results

Download the [English benchmark viewer](docs/en/benchmark.html) with **Download raw file** on GitHub and open it in a browser. The file includes the rerun data and map slices. No ROS 2 installation or server is required.

Try **FAST-LIO2 · Front end** against **FAST-LIO2 · Front end + HBA**. Drag the timeline to read the errors at the same instant. Switch floors to inspect the accumulated maps. [Methods and results](docs/en/results.md) · [Per-scan errors](docs/reports/backend_04/source_run/errors.csv) · [First benchmark (Chinese)](docs/reports/backend_04/index.html)

## Navigation experiments

On the [north loops route](docs/en/stairs.md#changing-the-route), all eight offline path queries succeeded. On the final flight of stairs, six of ten reference regions still showed height errors above 10 cm in both directions.

### Stair traversability

<details>
<summary>Case study from a separate south route · tracing a path height back to the LiDAR scan</summary>

**Does a path across a staircase follow the treads?** On [run 04](docs/en/stairs.md), all three fusion methods scored above 99% map F1, and PCT found paths in both directions between floors 3 and 4. Yet at [100 sampled positions on the multi-frame paths](docs/en/stairs.md#how-the-audit-works), **86 heights came from the underside of a step**. We could not confirm that any of the other 14 came from the corresponding tread.

[![Cross-sections of step 3 showing the tread in blue and the underside in orange. Their vertical order reverses after mapping. Filtering removes most of the blue points.](docs/reports/forward_lidar/fusion_layers_en.svg)](docs/en/stairs.md#one-step-two-observations)

*The first two panels show the [same 623 returns](docs/reports/forward_lidar/fusion_step.csv) projected with ground-truth poses and Point-LIO poses, respectively. The third shows the 293 returns retained by the near-range filter.*

The LiDAR saw the underside first and the tread from above about 52 seconds later. Pose errors placed the underside above the tread in the map. Filtering reduced the number of verified tread points in this sample from **254 to 9**. To investigate, keep the default first-point-per-voxel map as a baseline and [compare fusion settings](docs/en/workflows.md#compare-fusion-settings) on the same archive of individual scans.

**Body clearance also matters.** [Run 04](docs/en/stairs.md#body-clearance) yielded no path across the first two flights. On a [different map recorded with a vertical LiDAR at 0.70 m on the north route](docs/en/stairs.md#body-clearance), the planner found paths up and down all three flights with the top of the body model 0.70 m above the ground. Raising the top to 0.92 m left all six searches without a path.

</details>

## Documentation

[English documentation](docs/en/README.md) · [中文文档](docs/README.md)

| Task | Guide |
| --- | --- |
| Set up a run | [BuildingFull and all 11 presets](docs/en/recording.md) · [Command reference](docs/en/workflows.md) |
| Understand the system | [Data flow](docs/en/architecture.md) · [ROS 2 interfaces](docs/en/architecture.md#localization-interface) · [Map format](docs/en/architecture.md#map-files) |
| Evaluate the results | [Odometry, mapping and localization](docs/en/results.md) · [Stair heights and floor connectivity](docs/en/stairs.md) |
| Inspect the full engineering records | [Module tables (Chinese)](docs/module_io.md) · [Experiment archive (Chinese)](docs/reports/README.md) |

## Acknowledgments

### Gazebo scene

Thanks to [Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) for the 30 outdoor columns, three arches, walls, partitions, multi-story building and stairs. NavLab uses [Building.sdf](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf), the [building model](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building/model.sdf) and the [Building.dae mesh](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/models/Building.dae) from commit [`44eddc6`](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup).

NavLab packages the scene as `BuildingFull` and adds LiDAR, IMU, waypoint following and recording. The PCD maps in the reports come from processing the simulated recordings. See the [asset sources, license notes and setup instructions](docs/en/recording.md#scene-attribution).

### Algorithms and tools

Thanks to the maintainers of [ROS 2](https://github.com/ros2/ros2), [Gazebo](https://github.com/gazebosim/gz-sim), [ros_gz](https://github.com/gazebosim/ros_gz) and the following projects.

| Use | Upstream projects and ports |
| --- | --- |
| Odometry and mapping | [Point-LIO](https://github.com/hku-mars/Point-LIO) and [dfloreaa ROS 2 port](https://github.com/dfloreaa/point_lio_ros2), [FAST-LIO](https://github.com/hku-mars/FAST_LIO) and [Ericsii ROS 2 port](https://github.com/Ericsii/FAST_LIO_ROS2), [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry), [KISS-ICP](https://github.com/PRBonn/kiss-icp), [GLIM](https://github.com/koide3/glim) |
| Optimization and mapping systems | [RTAB-Map](https://github.com/introlab/rtabmap), [HBA](https://github.com/hku-mars/HBA), [KISS-SLAM](https://github.com/PRBonn/kiss-slam), GLIM Global Mapping |
| Global localization and registration | [3D-BBS](https://github.com/KOKIAOKI/3d_bbs), [small_gicp](https://github.com/koide3/small_gicp), [ndt_omp](https://github.com/koide3/ndt_omp) |
| Standalone experiments | [Scan Context](https://github.com/gisbi-kim/scancontext) ([external comparison only](docs/en/results.md#global-initialization)), [PCL](https://github.com/PointCloudLibrary/pcl), [Patchwork++](https://github.com/url-kaist/patchwork-plusplus), [CSF](https://github.com/jianboqi/CSF), [staircase_autonomy](https://github.com/Prassi07/staircase_autonomy), [Nav2](https://github.com/ros-navigation/navigation2), [PCT Planner](https://github.com/byangw/PCT_planner), [DFKI traversability_generator3d](https://github.com/dfki-ric/traversability_generator3d) |

The [integration notes (Chinese)](src/third_party/README.md) cover drivers, optional components and experimental dependencies. For versions, see the [workspace manifest](src/third_party/third_party.repos), [traversability manifest](experiments/traversability/sources.repos) and [segmentation requirements](experiments/ground_segmentation/requirements.txt).

## License

NavLab uses the [GNU General Public License v2.0](LICENSE). Third-party projects retain their respective copyrights and licenses.
