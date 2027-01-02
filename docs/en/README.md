# NavLab field guide

[Project home](../../README.md) · [中文文档](../README.md) · [Source code](../../src/) · [Experiment code](#experiment-code)

NavLab supports quadruped navigation research with a repeatable ROS 2 workflow. Start with a Gazebo recording, compare mapping pipelines, then use an exported map for localization and offline planning experiments.

| What would you like to do? | Start here | What to look for |
| --- | --- | --- |
| Compare SLAM pipelines | [Benchmark and localization results](results.md) · [Offline viewer](benchmark.html) | Compare trajectories and map slices across 18 configurations. Download the HTML and open it locally. |
| Try mapping and localization | [Two-bag quick start](../../README.md#quick-start) | Two synthetic bags, a versioned map and a trajectory in the map frame. |
| Collect data | [BuildingFull recording guide](recording.md) | Pick a mount and route, record an MCAP and verify the timestamps. |
| Process a recording | [Command guide](workflows.md) | A point cloud, pose history, optional optimization and localization diagnostics. |
| Test a multi-floor map | [Automatic floor extraction](workflows.md#automatic-floor-extraction) · [Results](stairs.md#changing-the-route) | Candidate floors, static paths and separate checks for clearance and height error. |
| Connect a front end | [Architecture and ROS 2 interfaces](architecture.md) | Topics, timestamps, frames, transform ownership and failure behavior. |
| Inspect a failure without installing ROS | [Stair height case study](stairs.md) | Trace a planned height back to a LiDAR return. Check the numbers directly from CSV. |

## What you get in a clone

The repository includes code, pinned dependency manifests, waypoint files, selected per-sample results and the [interactive rerun](benchmark.html). The building mesh is fetched separately. Large rosbag files, point clouds and complete run archives stay local. A new recording reproduces the setup with fresh sensor noise and timing.

Use `./navlab.sh --lang en` for the English menu or run the commands in these guides directly. See [language settings](workflows.md#language) to select a language for the entire terminal session. Links marked **Chinese** lead to the original engineering notes and detailed reports.

## Experiment code

| Task | Source |
| --- | --- |
| Data collection | [Recording presets](../../experiments/forward_lidar/presets.py) · [Sensor checks](../../experiments/forward_lidar/verify.py) |
| Mapping and localization | [Pipeline benchmark](../../src/navlab_bringup/scripts/benchmark.py) · [Map evaluation](../../src/navlab_evaluation/navlab_evaluation/benchmark.py) · [Localizer](../../src/navlab_localization/scripts/localization_node.py) |
| Perception | [Ground segmentation](../../experiments/ground_segmentation/) · [Stair detection](../../experiments/stair_detection/) · [Terrain analysis](../../experiments/terrain/) |
| Planning | [Single-floor Nav2](../../experiments/navigation/run.py) · [Multi-floor PCT](../../experiments/traversability/auto_floors.py) |

[Full experiment index (Chinese)](../../experiments/README.md)

## Which run is which?

- **04** is the historical south ascent with an upright LiDAR at 0.70 m. It supplied the SLAM benchmark and the stair return audit. Those studies used different numbers of frames.
- **03** is a separate recording on the same route with an ideal IMU profile and missing samples. It served as a localization query. Today's recording presets use noisy IMU data.
- **North** denotes a different route. Mount, height and survey pattern matter. Use the [preset table](recording.md#choose-a-preset) before comparing results.

The simulation moves a six-degree-of-freedom sensor rig. Navigation experiments produce paths on saved maps. No robot has walked these paths in this evaluation.

[Full report index (Chinese)](../reports/README.md) · [Detailed package documentation (Chinese)](../README.md) · [Upstream projects](../../README.md#acknowledgments)
