# SLAM and localization results

[English guide](README.md) · [Run the benchmark](workflows.md#back-ends-and-benchmarks) · [Stair audit](stairs.md)

**What changes when the trajectory improves?** On run 04, refining FAST-LIO2 directly with HBA lowered position RMSE from 13.52 to 10.83 cm. Map F1 fell from 94.49% to 92.60%. These metrics describe different errors. The [offline viewer](benchmark.html) lets you compare the two maps and trajectories at the same scale.

On GitHub, download the HTML with **Download raw file** and open it locally. It contains the data and images, so it works without ROS or an internet connection. Select two stages and drag the slider to compare simultaneous position errors. Switch between floors 2 and 4 or the side view. The slices accumulate the entire run and stay fixed as you move the slider. Expand the reference map to compare against the same observations at ground-truth poses.

## Which data went into each test?

Run 04 used the [south ascent](recording.md#match-the-published-runs), 49 waypoints over 226.12 m, an upright LiDAR at 0.70 m and a noisy IMU. The 275.341 s recording contained 2,753 scans, 55,066 IMU samples and 13,766 ground-truth poses. The scripted rig climbed three flights of stairs. It did not simulate foot impacts or gait.

| Question | Sample | What was held constant |
| --- | --- | --- |
| How accurate and fast is odometry? | 2,743 shared pose times for error, each front end's own paired frames for latency | Same bag, default settings, first common pose alignment |
| Does optimization help? | 275 scans selected from 2,742 common timestamps in a separate rerun | Same scans, 5 cm voxels and alignment rule for 18 stages |
| Which surface supplies a stair height? | 2,752 paired frames from Point-LIO | Same trajectory, different point selection rules |
| Can the system track on another run? | 2,745 query poses from run 03, 275 update attempts | Fixed Point-LIO map from run 04, same route recorded separately |

The 275-scan maps are for comparing pipelines. The localization map and the stair analysis use full-rate Point-LIO data. Run 03 used an ideal IMU and had missing samples. It is a historical query, not a second noisy run.

## Front-end odometry

The original front-end test ran sequentially on an Intel Core Ultra 9 185H with GPU acceleration for GLIM. All five front ends accounted for all 2,753 scans. Startup accounts for the different pair counts. KISS-ICP used only LiDAR. The others also consumed IMU data.

| Front end | Paired scans | Position RMSE (cm) | Peak error (cm) | Mean (ms) | P95 (ms) | Over 100 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| GLIM | 2,743 | 6.44 | 13.20 | 62.08 | 84.79 | 2 |
| Point-LIO | 2,752 | 6.64 | 12.33 | 11.52 | 16.23 | 0 |
| FAST-LIO2 | 2,750 | 13.61 | 23.24 | 10.96 | 15.41 | 0 |
| DLIO | 2,752 | 14.32 | 50.70 | 6.43 | 11.76 | 0 |
| KISS-ICP | 2,753 | 178.29 | 322.24 | 39.86 | 46.20 | 1 |

GLIM and Point-LIO differed by 2 mm in RMSE in this run. At the 95th percentile, Point-LIO used about one fifth of GLIM's processing time. The timer covers front-end processing and adapter overhead. Queueing and map accumulation are separate. These one-run measurements cannot establish end-to-end real-time performance or rank methods across environments.

[Front-end experiment log (Chinese)](../mapping_experiments.md#五个前端的整包测试) · [Sensor assumptions](architecture.md#sensor-contract)

## Back-end comparison

The rerun selected every tenth common timestamp from 4.2 to 278.2 s. Native GLIM and KISS-SLAM ran at the original rate. The external RTAB-Map and HBA stages used the common sample set. Native results compare stages of the same native run. The standalone GLIM odometry adapter does not enable global mapping.

**Trajectory error** uses the first common pose to align with ground truth, without fitting over the entire path. **Map F1** is the harmonic mean of two fractions, estimated points within 10 cm of a reference point and reference points within 10 cm of an estimated point. The reference uses the same scans at ground-truth poses. Unobserved surfaces can be absent from both maps.

| Pipeline | Front end | Back end | Front end + HBA | Back end + HBA |
| --- | ---: | ---: | ---: | ---: |
| Point-LIO | 6.66 / 99.28 | 6.66 / 99.28 | 11.64 / 92.25 | 11.81 / 91.40 |
| FAST-LIO2 | 13.52 / 94.49 | 13.52 / 94.49 | 10.83 / 92.60 | 11.60 / 91.69 |
| DLIO | 14.25 / 78.60 | 14.25 / 78.60 | 12.29 / 87.44 | 12.35 / 87.99 |
| GLIM | 6.11 / 97.04 | 8.07 / 93.66 | — | 12.04 / 88.82 |
| KISS-SLAM | 178.51 / 55.91 | 178.51 / 55.91 | — | 172.14 / 51.04 |

Each cell gives **position RMSE (cm) / map F1 (%)**. Dashes indicate untested combinations. [Rerun metrics](../reports/backend_04/source_run/metrics.csv) · [Per-scan errors](../reports/backend_04/source_run/errors.csv)

## Repeatability

All three RTAB-Map pipelines produced zero loop-closure edges. KISS-SLAM built one submap and accepted no loops. GLIM built four submaps with six geometric matching factors in both runs. Its position RMSE fell from 12.24 to 7.31 cm in the [first comparison](../reports/backend_04/metrics.csv) but rose from 6.11 to 8.07 cm in the rerun. The saved configuration was unchanged. The logs do not establish a cause for the difference.

To repeat a comparison, reuse one recording, record the exact run directories and preserve timestamps. Freshly generated bags can vary. CSV file paths refer to the original workstation's run artifacts. [Original comparison notes (Chinese)](../reports/backend_04/README.md)

## Global initialization

A Point-LIO map built from run 04 served as the reference. Each of 35 stationary tests supplied a gravity-aligned scan without a known position or yaw. The test included on-route starts, reversed headings, off-route starts and similar geometry on different floors. The 35 poses cover 30 locations. A passing estimate needed less than 0.5 m position error **and** less than 5° yaw error.

| Experiment | Passed | False accepts | No result |
| --- | ---: | ---: | ---: |
| Scan Context + GICP, external comparison | 17 | 12 | 6 |
| 3D-BBS + GICP, original 3 s comparison | 30 | 0 | 5 |
| 3D-BBS + GICP, integrated 5 s configuration | 32 | 0 | 3 |

The integrated configuration also introduced a minimum score and correction gates. The two extra successes cannot be attributed to search time alone. In the integrated test, the three timeouts were indoor starts away from the mapping trajectory. Median position error among returned poses was 6.73 cm. Median total search and refinement time including failed attempts was 1.15 s, excluding index construction. Zero observed false accepts is a result for this sample only.

[Start poses](../reports/bbs_initialization/plan.csv) · [Per-start results](../reports/bbs_initialization/starts.csv) · [External comparison (Chinese)](../reports/bbs_initialization/comparison/README.md) · [Defaults](../../src/navlab_localization/config/bbs.yaml)

## Continuous tracking

Run 03 followed the same route as run 04. After initialization, each method tracked locally with an update every ten query poses. The global initialization test above and this trajectory test measure different capabilities.

| Method | Accepted updates | Position RMSE | Rotation RMSE |
| --- | ---: | ---: | ---: |
| GICP | 275/275 | 6.41 cm | 0.336° |
| VGICP | 269/275 | 11.91 cm | 0.416° |
| NDT-OMP | 275/275 | 7.30 cm | 0.348° |

An accepted update passed the registration gates. Only a comparison with ground truth measures the remaining error. This test did not exercise automatic recovery after loss. [Replay audit](../reports/bbs_initialization/replay_audit.json) · [Repeat with your own data](workflows.md#offline-localization)

## Single-floor planning

A separate test projected the full Point-LIO map into a static grid. Nav2 used the XY position of an accepted GICP estimate from the run 03 replay at 50.7 s as a start. It returned a 23.90 m path to the entrance. Two additional goals inside an occupied or unknown cell each returned an empty path. There was no motion controller or live replanning.

[Path results](../reports/navigation_04/paths.json) · [Arch clearance measurements](../reports/navigation_04/arches.json) · [Multi-floor results](stairs.md)

## Ground labels

Independent experiments compared PCL RANSAC, Patchwork++ and CSF. They classify individual points in scans or maps. The [label reader](../../src/navlab_perception/navlab_perception/ground.py) checks that labels correspond to the original points. The Nav2 experiment uses a height projection and the PCT experiment uses the XYZ cloud directly. Neither consumes these labels. [Measurements](../reports/ground_segmentation/summary.json) · [Full study (Chinese)](../reports/ground_segmentation/README.md)
