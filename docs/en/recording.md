# Record BuildingFull in Gazebo

[English guide](README.md) · [Process a bag](workflows.md) · [Original setup notes (Chinese)](../recording.md)

To compare SLAM pipelines, **record once and replay the same bag**. For independent localization, collect a second run in the same scene. To test fusion, keep the trajectory fixed and reuse the same full-rate archive.

## Prepare the scene

Complete [container setup](../../README.md#1-set-up-the-development-container) first. The scene uses a GPU LiDAR even when Gazebo runs headless. Leave the `lidar-simulation` container running. From the repository root **on the host**, run the following commands with Python 3 available.

```bash
./navlab.sh prepare-scene --download
./navlab.sh prepare-scene --check
```

The [setup script](../../src/navlab_simulation/scripts/prepare_scene.py) checks the upstream files and generated models against pinned hashes. It verifies existing assets without overwriting them. If you already have a checkout of the [pinned upstream revision](https://github.com/Robot-Nav/Legbot_3D_Nav/tree/44eddc6646213f04181811cee406d270eb66e92f), use `./navlab.sh prepare-scene --source $HOME/Datasets/Gazebo/repos/legbot` with the actual repository path. The checkout must contain `src/legbot_bringup/`.

The host directory `$HOME/Datasets` mounts read-only at `/datasets` inside the container. Expect five files under `Gazebo/models/legbot/` there.

- `Building.dae` contains the mesh.
- `Building/model.config` and `Building/model.sdf` describe its appearance and collision geometry.
- `BuildingFull/model.config` and `BuildingFull/model.sdf` add the surrounding environment.

Run `./navlab.sh prepare-scene --check` inside the container to verify the mount. The [world](../../src/navlab_simulation/worlds/building_full.sdf) loads `model://legbot/BuildingFull` and the sensor rig. If you only see the building, check the world filename and resource search path.

## First recording

Stop any other simulation, replay or recorder in the same ROS domain. On the host, preview the short route first.

```bash
./navlab.sh record-preset --list
./navlab.sh record-preset south_short --dry-run
./navlab.sh record-preset south_short
```

Listing and previewing work without ROS. They do not check GPU access or scene availability. The last command starts Gazebo, waits for sensors, records six topics, follows the waypoints, stops and verifies the MCAP. Historical sizes were about 1–2 GiB for the short run and 6–8 GiB for typical full runs. Allow more for longer routes and full-rate archives.

## Choose a preset

All [eleven presets](../../experiments/forward_lidar/presets.py) use the noisy IMU profile. Pitch is about body +Y. Height is the scan center above level ground. The mount adapter rotates the recorded points into `lidar_link`.

| Preset | Pitch | Height | Route and purpose |
| --- | ---: | ---: | --- |
| `south_short` | 0° | 0.70 m | First seven outdoor waypoints, no stairs |
| `south_upright_70` | 0° | 0.70 m | South ascent, historical run 04 benchmark configuration |
| `south_inverted_50` | 180° | 0.50 m | South ascent, current manual simulation default |
| `north_inverted_50` | 180° | 0.50 m | North ascent, baseline for fusion and coverage |
| `north_survey_50` | 180° | 0.50 m | [Additional coverage on floors 2 and 3](../../experiments/forward_lidar/north_survey.yaml) |
| `north_loops_50` | 180° | 0.50 m | [59 waypoints](../../experiments/forward_lidar/north_loops.yaml), including a loop through the fourth-floor hall |
| `north_inverted_70` | 180° | 0.70 m | North ascent at a different height |
| `north_forward_up` | 90° | 0.70 m | Vertical, forward-facing LiDAR, ascent |
| `north_forward_down` | 90° | 0.70 m | Same mounting, descent |
| `north_tilt30` | 30° | 0.70 m | North ascent, forward tilt |
| `north_tilt45` | 45° | 0.70 m | North ascent, steeper tilt |

The [south route](../../src/navlab_simulation/config/waypoints.yaml) passes through the first arch. The [baseline north route](../../experiments/forward_lidar/north.yaml) goes around that arch and through the next two. Changing a bag name cannot change sensor orientation or route.

## Match the published runs

| Reference | Bag name on first recording | What it reproduces |
| --- | --- | --- |
| 04 | `building_full_south_upright_ascent_noisy` | The conditions of the upright [SLAM comparison](results.md#front-end-odometry) and [stair audit](stairs.md) |
| 03 | `building_full_south_upright_ascent_ideal` | Historical query with an ideal IMU and missing samples. No current noisy preset duplicates it. |
| North baseline | `building_full_north_inverted_h50cm_ascent_noisy` | Inverted 0.50 m run with short coverage on upper floors |
| North loops | `building_full_north_loops_inverted_h50cm_ascent_noisy` | [Four-floor experiment](stairs.md#changing-the-route) |

To collect the two inputs for the fusion study, run `./navlab.sh record-preset north_inverted_50 south_upright_70`. To compare the later survey routes, run `./navlab.sh record-preset north_survey_50 north_loops_50`. Multiple presets run in order. A failure stops the batch.

## Verify the output

Use the name printed by the recorder. If a bag or recording directory already exists, the recorder adds `_repeat_<timestamp>`. A fresh recording can differ in start time, frame count and noise.

| Location | Check |
| --- | --- |
| `bags/<name>/` | MCAP and `metadata.yaml`. Run `./navlab.sh check-bag bags/<name>` with the actual name. |
| `data/recordings/<name>/` | `scene.sdf`, `route.yaml`, `bridge.yaml` and process logs. A successful preset writes `result.json` after checks. |

The [six topics](architecture.md#sensor-contract) should be present. For synchronized scoring, check the first and last scans as well as gaps. The clock, IMU and ground truth should each match every scan stamp. A historical `south_short` run had 408 scans and 407 Point-LIO pairs after initialization. Use the counts from your own run.

## Scene attribution

[Robot-Nav / Legbot_3D_Nav](https://github.com/Robot-Nav/Legbot_3D_Nav) supplied the [world](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/src/legbot_bringup/worlds/Building.sdf), building and mesh. The [upstream notices](https://github.com/Robot-Nav/Legbot_3D_Nav/blob/44eddc6646213f04181811cee406d270eb66e92f/THIRD_PARTY_NOTICES.md) discuss the integration code. The pinned revision does not give the mesh a separate license entry. Check upstream terms before redistributing assets. NavLab downloads the scene separately.
