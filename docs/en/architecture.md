# Architecture and ROS 2 interfaces

[English guide](README.md) · [Commands](workflows.md) · [Full interface tables (Chinese)](../module_io.md)

NavLab has two entry points for sensor data. A running simulator supplies live topics. A recorded bag supplies repeatable input for offline tests. Both feed the same front-end interface. A mapping run can later supply a map or a query archive.

| Stage | Input | Output and consumer |
| --- | --- | --- |
| [Simulation](../../src/navlab_simulation/launch/simulation.launch.py) | BuildingFull, mount configuration, waypoints | The bridge and mount adapter publish LiDAR, IMU, time and ground truth. A waypoint follower uses ground truth to command the rig. |
| [Bag replay](../../src/navlab_bringup/scripts/bag_source.py) | MCAP scans and, where required, IMU samples | Offline replay waits for a pairing or initialization acknowledgment. The evaluator gets a separate ground-truth trajectory. Recorded TF and velocity commands stay out of the estimator. |
| [Odometry](../../src/navlab_localization/navlab_localization/frontends.py) | Scans for KISS-ICP. Scans and IMU for Point-LIO, FAST-LIO2, DLIO and GLIM | A pose and a body-frame scan with matching timestamps feed the recorder or the localizer. During initialization, the front end can send only `/lio/initializing`. |
| [Map recorder](../../src/navlab_mapping/scripts/map_recorder.py) | Matched poses and scans | Accumulates points in `odom`. Saves a trajectory, point cloud, metadata and optionally per-scan clouds for later processing. |
| [Map catalog](../../src/navlab_mapping/navlab_mapping/catalog.py) | A selected mapping stage | Validates and exports an immutable version for localization. Later exports get new version numbers. |
| [Localization](../../src/navlab_localization/scripts/localization_node.py) | A validated map version and a live front end, or a separate query archive for replay | Online pose, correction transform and status, or offline trajectory and error records. |
| [Evaluation](../../src/navlab_evaluation/navlab_evaluation/benchmark.py) | Synchronized estimates and reference poses | Position and rotation errors, map overlap and comparative reports. |
| [Traversability](../../experiments/traversability/auto_floors.py) | One saved XYZ cloud | Floor candidates and static paths on disk. No commands to a robot or Gazebo. |

## Platform control

Run `./navlab.sh simulation control:=platform` to test the simulated motion controller independently of navigation. Keep `follow:=false`. The default `control:=direct` retains the six-axis acquisition interface on `/cmd_vel`. In platform mode the motion plugin ignores that channel.

| ROS 2 topic | Type | Direction and meaning |
| --- | --- | --- |
| `/platform/cmd_vel` | `geometry_msgs/msg/TwistStamped` | One sender, nominally 20 Hz. Use simulation time and `base_link`. Command forward and left in m/s and yaw in rad/s. Set other axes to zero. |
| `/platform/applied_velocity` | `geometry_msgs/msg/TwistStamped` | The plugin reports the constrained velocity it applies to Gazebo at 50 Hz. This is a control signal, independent of position estimates. |
| `/platform/status` | `std_msgs/msg/String` | The command state at 50 Hz is `waiting`, `active`, `timeout` or `rejected`. An active command can request zero speed. |

Invalid commands trigger braking. A command expires 0.50 s after its timestamp. Repeated timestamps cannot extend it. Send fresh zero commands to stop and monitor the velocity during deceleration. The [BuildingFull test](../../src/navlab_simulation/test/check_platform.py) checks motion against ground truth. The separate [outdoor experiment](../../experiments/navigation/live.py) pairs live scans with estimated poses, marks new obstacles, runs A* by default and tracks the path. The [search comparison](../reports/search/README.md) also covers the original SciPy Dijkstra implementation. The historical Dijkstra run with a newly inserted stationary box covered 23.16 m in 38.3 s. The baseline covered 21.46 m in 35.7 s. [Results and limitations in Chinese](../reports/avoidance/README.md). The [closed-loop runner](../../experiments/navigation/closed_loop.sh) defaults to Nav2 Constrained Smoother and MPPI Omni in both scenes. Use `--controller lookahead` to reproduce the [controller comparison](../reports/search/paired.md). The [fixed-route comparison](../reports/search/paired.md) switches between two archived paths when live scans detect a blockage. Physical hardware remains untested.

## Sensor contract

The [simulation model](../../src/navlab_simulation/models/lidar_platform/model.sdf) uses a 360° horizontal field of view, 1,440 horizontal samples, 64 vertical samples and a 0.1–40 m range. Scans are simultaneous snapshots. The LiDAR and IMU are colocated. The noisy IMU profile adds independent white noise without extra bias or random walk. This simplifies timing, calibration and motion distortion relative to a physical sensor.

The bridge publishes raw points in `forward_sensor`. The [mount adapter](../../src/navlab_simulation/scripts/lidar_mount.py) rotates them into `lidar_link` before recording. The simulated `lidar_link` coincides with `base_link`. Replaying a preset bag applies no second rotation.

| Topic | Message | Meaning |
| --- | --- | --- |
| `/lidar/points` | `sensor_msgs/PointCloud2` | 10 Hz, `lidar_link`, meters |
| `/lidar/imu` | `sensor_msgs/Imu` | 200 Hz, `lidar_link`, acceleration in m/s² and angular velocity in rad/s |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Reference for scripted acquisition and independent scoring |
| `/cmd_vel` | `geometry_msgs/Twist` | Command from the acquisition controller |
| `/tf` | `tf2_msgs/TFMessage` | Simulation transforms in the recording |

A physical sensor needs its own timing, frame, extrinsic and motion compensation checks before these assumptions can be reused.

## Localization interface

The online node is `/localization`. The front end owns `odom → base_link`. The localizer owns `map → odom` when `publish_tf` is enabled. At the same sensor time, composing those transforms gives `map → base_link`.

| Topic | Direction | Contract |
| --- | --- | --- |
| `/lio/odom` | In | `nav_msgs/Odometry`, parent `odom`, child `base_link`. The localizer reads the pose. |
| `/lio/cloud_body` | In | `sensor_msgs/PointCloud2` in `base_link`. Finite float32 XYZ at byte offsets 0, 4 and 8. Upstream handles deskew and extrinsics. |
| `/localization/pose` | Out | `geometry_msgs/PoseStamped` for `base_link` in `map` at the matched stamp. |
| `/tf` | Out | `tf2_msgs/TFMessage` for `map → odom` only. Disable with `-p publish_tf:=false` if another node owns this transform. |
| `/localization/status` | Out | `diagnostic_msgs/DiagnosticArray` with registration status and map version. |

The localizer uses reliable, volatile QoS with Keep Last 16. The front end publishes odometry with depth 16 and scans with depth 8. The synchronizer queues up to 16 samples per input and pairs **exact header timestamps**. An unmatched sample never triggers a registration. Consumers must check freshness even if the last status was successful.

## Initialization and tracking

1. On startup the node validates the [map files](#map-files) and builds an index. Without an explicit initial correction, [3D-BBS](../../src/navlab_localization/config/bbs.yaml) uses odometry roll and pitch to level a scan and searches XYZ and yaw on the CPU. The map and odometry must agree on gravity.
2. The [registration method](../../src/navlab_localization/config/registration.yaml) refines the candidate against the original scan. The default is GICP. VGICP and NDT-OMP are alternatives. A supplied `initial_map_odom` skips global search. It is a correction in `x y z qx qy qz qw` order, with translation in meters and a unit quaternion.
3. The first pair triggers registration immediately. The default update limit thereafter is 1 Hz in sensor time. Between accepted updates, odometry propagates pose at the matched input rate.
4. Before the first acceptance, a failed search produces diagnostics and retries without publishing a global pose or TF. After a rejection during tracking, the node keeps the previous correction for prediction and pauses pose and TF output until registration succeeds again. It does not automatically detect loss and restart global search.

Restart the node when changing maps or processing a clock rewind. [Online checks](workflows.md#online-localization) cover the startup order and diagnostic topics.

## Map files

Keep the full `maps/<name>/vNNN/` directory together. A `navlab.map.v1` manifest in `run.json` records provenance, frames, point counts and checksums. `map.pcd` stores binary float32 XYZ in `map`. The trajectory is `frontend.tum` or `optimized.tum`. The catalog checks these files before loading. Online use needs this version and a live front end. Offline scoring also needs the original ground truth and a query archive with individual scans.

## Planning boundary

The single-floor [Nav2 experiment](../../experiments/navigation/) projects a height band into a static occupancy grid. The multi-floor [PCT experiment](stairs.md#automatic-floor-extraction) works directly on the saved 3D cloud. [Ground segmentation](../../experiments/ground_segmentation/) and label checks remain independent experiments. The online tower trial follows a saved PCT path, using segment-wise smoothing, clearance checks and MPPI for planar control by default. An independent height controller moves the simulated carrier vertically.
