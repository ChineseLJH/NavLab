# Run NavLab from the command line

[English guide](README.md) · [Recording presets](recording.md) · [Full menu reference (Chinese)](../workflows.md)

Start with the [container and source setup](../../README.md#1-set-up-the-development-container). Run commands from the repository root. The examples use Bash. No menu interaction is required.

## Language

Run `./navlab.sh --lang en` for the English menu or `./navlab.sh --lang zh` for Chinese. Enter a number to choose an action, press Enter for the default, type `b` to return to the main menu or `q` to quit.

Put `--lang` before the command, as in `./navlab.sh --lang en mapping --help`. To set the language for your terminal session, use `export NAVLAB_LANG=en`. The command-line flag takes priority over the environment variable. If neither is set, the script checks `LC_ALL`, `LC_MESSAGES` and `LANG` in order. Chinese locales select Chinese. Other locales select English.

The wrapper passes this setting to the container. It applies to the NavLab menu, previews and prompts. ROS and third-party logs may use their own language. Bag names, map identifiers, archived metrics and generated reports keep their original format.

## Environment

- Inside the dev container, the repository is `/workspace`. On the host, the wrapper forwards ROS tasks to the running `lidar-simulation` container. Host-side map export and checks require Python 3.11+, NumPy and PyYAML. You can run them inside the container instead.
- The default ROS domain is 168. To isolate a run, use `export NAVLAB_DOMAIN_ID=177 ROS_DOMAIN_ID=177` in each participating terminal. The wrapper reads the first variable and direct ROS commands use the second.
- To upgrade an old dev container, save files you need from its writable layer before rebuilding. The workspace is bind-mounted. Starting an old container does not update mounts or its default user.
- `./navlab.sh test` builds the workspace and runs unit tests. It does not start a simulation or run the full navigation experiments.

## Map a bag

Use a [checked recording](recording.md#verify-the-output). Replace the example bag name with the exact name printed at capture. A preview shows the planned configuration. The second command runs Point-LIO and saves each matched scan so that later fusion runs can reuse it.

```bash
bag=building_full_south_upright_ascent_noisy
./navlab.sh mapping --bag "$bag" --frontend pointlio --stride 1 --dry-run
./navlab.sh mapping --bag "$bag" --frontend pointlio --stride 1
./navlab.sh maps runs "$bag" pointlio
```

The default stage is `data/mapping/<bag>/<timestamp>/frontend/`. Check `run.json`, `frontend.tum`, `map.pcd` and `clouds/<ns>.pcd`. Keep `ground_truth.tum` for scoring. If there is just one run for that name, the following selects its directory. With multiple runs, set `archive` to one explicit path from `maps runs`.

```bash
runs=(data/mapping/"$bag"/*/frontend)
if [[ ${#runs[@]} == 1 && -d ${runs[0]} ]]; then
    archive=${runs[0]}
else
    unset archive
    echo "Select one frontend directory from the list above."
fi
```

## Compare fusion settings

The default `first` map keeps the first measured point per voxel. Use the same original front-end directory for both commands. Each writes a separate `fusion/` stage and keeps the trajectory unchanged.

```bash
./navlab.sh mapping --archive "${archive:?select a frontend directory}" --fusion multiframe
./navlab.sh mapping --archive "$archive" --fusion near20
./navlab.sh maps runs near20
```

- `multiframe` gives each frame one vote per voxel. It keeps the measured point nearest the mean, breaking ties in favor of the earlier frame.
- `near20` starts there, examines up to 32 neighbors within 12 cm and considers neighbors measured at less than two thirds of the candidate's range. It drops the candidate if its frame support is below 20% of the strongest eligible neighbor's support. See the [tread loss example](stairs.md#what-the-filter-removed).

These options require offline `pointlio`, `fastlio2` or `dlio` without a back end or HBA. Running either option directly from a bag forces stride 1. A sparse archive cannot recover missing scans. Return to the bag if needed.

## Back ends and benchmarks

For one pipeline, prepare just the components you need. The `all` target prepares RTAB-Map and HBA. GLIM global mapping and KISS-SLAM have separate targets.

```bash
./navlab.sh prepare-backend all
./navlab.sh mapping --bag "$bag" --frontend pointlio --backend rtabmap --refine hba
```

Use `--archive "$archive" --backend rtabmap` in place of the bag and front-end arguments to reprocess a compatible original LIO archive. Omit `--refine hba` to skip refinement. Short synthetic bags have too few keyframes for HBA.

For the five-pipeline comparison, run the following after `prepare-backend all`. Use a full bag with synchronized IMU and ground truth.

```bash
./navlab.sh prepare-backend glim_native
./navlab.sh prepare-backend kiss_slam
./navlab.sh benchmark "bags/$bag" --stride 10
```

Look under `data/benchmarks/<batch>/reports/<timestamp>/` for `index.html`, `metrics.csv` and `errors.csv`. To regenerate a report, pass the batch directory containing `benchmark.json` to `./navlab.sh report`. The generated UI is Chinese. The [translated viewer](benchmark.html) contains the published run 04 rerun, with [methods and interpretation](results.md).

## Export and check a map

Use the stage you want to localize against. The following exports the original Point-LIO map. To use a fused or optimized map, substitute the corresponding stage directory. Use the actual version printed by export.

```bash
./navlab.sh maps export "${archive:?select a frontend directory}" building
./navlab.sh maps list
./navlab.sh maps info building/v001
./navlab.sh maps check building/v001
./navlab.sh maps view building/v001
```

Close RViz before continuing. Exporting the same name increments the version. A bare name resolves to the latest version. Pin `building/v001` or its replacement for comparisons. Use `--allow-partial` only if you deliberately want a limited or interrupted run.

## Offline localization

Process a second recording, here called `building_query`, with the same scene and a different bag path. No second map export is needed. The example assumes one query run. Replace the wildcard with a specific timestamp if there are several.

```bash
./navlab.sh mapping --bag building_query --frontend pointlio --stride 10
out="data/localization/replay_$(date +%Y%m%d_%H%M%S)"
./navlab.sh localize --replay building/v001 data/mapping/building_query/*/frontend "$out" \
  --methods gicp vgicp ndt --stride 10
```

The output directory must be new. The replay stride must be a positive multiple of the query archive stride. Keep ground truth from both runs. Initialization defaults to 3D-BBS. Use `--init identity` only when the initial origins and orientations agree.

Read `results.json` before comparing RMSE. Check `updates`, `accepted`, `skipped_updates` and `first_stamp_ns`. Timing includes failed attempts. Trajectory scoring starts once a correction exists. For `uninitialized`, inspect the method's JSONL file. A successful method also produces a TUM trajectory.

## Online localization

Start the localizer first. In terminal 1, wait for `gicp ready on building/v001`.

```bash
./navlab.sh localize --ros-args -p map_id:=building/v001 -p method:=gicp
```

In terminal 2, supply a front end if one is not running. This example replays a bag at real-time speed and also creates a mapping run. For standalone live mapping from Gazebo, use `./navlab.sh mapping --sim --frontend pointlio --rviz` in a separate session.

```bash
./navlab.sh mapping --bag building_query --mode realtime --frontend pointlio --rviz
```

In a third container terminal on the same domain, check status first. A rejected registration can leave the pose command waiting. Look at [failure behavior](architecture.md#initialization-and-tracking) before interpreting the RViz view in `odom`.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /localization/status --once
ros2 topic echo /localization/pose --once
ros2 run tf2_ros tf2_echo map base_link
```

## Automatic floor extraction

This optional experiment runs on the **host** with an NVIDIA GPU, a compatible CUDA driver, `uv` and Noto Sans CJK for the generated plot. It reads a Z-up binary XYZ PCD in meters. A fused stage uses `odom` and an exported map uses `map`. Keep each result in its input frame.

First build the native A* component **inside the container**. These commands use the PCT part of the [pinned dependencies](../../experiments/traversability/sources.repos) and the same compiler options as [build.sh](../../experiments/traversability/build.sh). The separate DFKI comparison is unnecessary for this command.

```bash
d=data/navigation/pct_en
mkdir -p "$d/deps"
git clone https://github.com/byangw/PCT_planner.git "$d/deps/pct"
git -C "$d/deps/pct" checkout --detach 35cd73fd82bcd51bc538429294af7646b2a09815
pct="$d/deps/pct/planner/lib/src"
g++ -std=c++17 -O2 -DNDEBUG -I/usr/include/eigen3 -shared -fPIC -I"$pct" \
  "$pct/a_star/a_star_search.cc" experiments/traversability/astar.cpp -o "$d/astar.so"
```

Then, **on the host**, create the Python environment once in the shared workspace. Set `NAVLAB_PCT_ROOT` again whenever you open a new shell.

```bash
export NAVLAB_PCT_ROOT="$PWD/data/navigation/pct_en"
uv venv --python 3.12 "$NAVLAB_PCT_ROOT/venv"
uv pip install --python "$NAVLAB_PCT_ROOT/venv/bin/python" -r experiments/traversability/requirements.txt
```

For the [north loops study](stairs.md#changing-the-route), record `north_loops_50` and use its actual bag name in the following commands. The wildcard assumes exactly one fusion run for this bag. Use an explicit path otherwise.

```bash
bag=building_full_north_loops_inverted_h50cm_ascent_noisy
./navlab.sh mapping --bag "$bag" --frontend pointlio --fusion near20
./navlab.sh floors data/mapping/"$bag"/*/fusion/map.pcd data/navigation/loops_check
```

Choose a new output directory for each run. Check `results.json` for candidate floors, surfaces held for review and failed requests. `grid.npz` and `floors.npz` store grid data and masks. Successful paths have CSV files. `floors.png` shows the largest connected component per floor. Blank space can mean missing data, an obstacle, a failed clearance check or a disconnected region. No velocity commands are sent.
