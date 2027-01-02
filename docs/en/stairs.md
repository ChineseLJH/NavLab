# When a planner picks the underside of a stair

[English guide](README.md) · [Recording presets](recording.md) · [Original return audit (Chinese)](../reports/forward_lidar/fusion.md)

On one staircase, three Point-LIO maps all scored above 99% map F1 at a 10 cm threshold. PCT found paths up and down the flight on all three. When we traced the heights selected by the planner on the multi-frame map, **86 of 100 samples came from the underside of a step**. The other 14 could not be verified as the tread of that step.

This is a point cloud and planning experiment in Gazebo. The samples are path heights, not attempted footsteps. No physical robot climbed the stairs.

## One step, two observations

The south route used an upright LiDAR mounted 0.70 m above the ground. On the flight from floor 3 to floor 4, the sensor could see the underside of step 3 from below. It saw the upper surface later. The two sets of returns had median observation times about 52 seconds apart.

![Blue tread returns lie above the orange underside with ground-truth poses, then below it with estimated poses. Filtering leaves nine blue points.](../reports/forward_lidar/fusion_layers_en.svg)

| Verified surface | Median time | Median Z with ground-truth poses | Median Z with Point-LIO poses |
| --- | ---: | ---: | ---: |
| Underside | 161.3 s | 2.593 m | 2.647 m |
| Tread | 213.6 s | 2.644 m | 2.576 m |

In the reference projection the tread was about 5 cm above the underside. In the estimated map it was about 7 cm below it. Looking for the highest point in a slice can now favor the underside, even if the same grid cell contains a tread return.

For example, at X = 47.242 m and Y = −7.415 m, PCT chose Z = 2.6445 m on the way up. The corresponding ray hit the underside at 160.8 s. The highest confirmed tread point in that cell was at 2.5804 m, about 6.4 cm lower. [Per-sample trace](../reports/forward_lidar/fusion_path.csv)

## How the audit works

1. Build the map from 2,752 matched Point-LIO scans using 5 cm voxels. Keep the individual scans and poses. Use one ascent map for both directions of the query.
2. For each of ten steps, inspect five locations along each direction of travel. At each one, trace the selected height in the 10 cm PCT grid back to a map point and its source scan. The two directions can reuse a point.
3. Transform the ray using its time-matched simulation pose and find the first intersection with the building mesh. Count a tread or underside only when the first hit agrees with that step's corresponding horizontal surface. Keep ambiguous cases separate. Ray direction alone cannot identify the surface.
4. Separately, count verified map representatives in a 1.60 m by 0.44 m central window on each step. Point counts measure retained observations. They do not directly measure covered area or unique footholds.

The planner never saw the simulation ground truth or mesh. They were used after planning to check the source of each height. The [map F1 reference](results.md#back-end-comparison) uses the same scans and a 10 cm tolerance. That comparison can miss a local error between two closely spaced surfaces.

## What the filter removed

The first two maps use one point per occupied voxel. Multi-frame fusion changes which point represents a voxel. The optional [near-range filter](workflows.md#compare-fusion-settings) can remove the voxel's representative altogether.

| Map | Verified tread points, ten windows | Verified underside points | Path heights from tread / underside / other |
| --- | ---: | ---: | ---: |
| First point | 989 | 3,260 | 0 / 76 / 24 |
| Multi-frame | 1,061 | 3,454 | 0 / 86 / 14 |
| Multi-frame with `near20` | 26 | 2,794 | 0 / 89 / 11 |

On this route, the initial tread candidates had a median range of 4.85 m and support from three frames. Underside candidates had a median range of 2.22 m and support from 32 frames. The filter favored the closer, more frequently observed surface. On step 3 alone, **254 verified tread representatives fell to 9**, while 284 of 369 underside representatives remained.

## Check the numbers without ROS

Run this from the repository root with Python 3. The committed [path samples](../reports/forward_lidar/fusion_path.csv), [step 3 returns](../reports/forward_lidar/fusion_step.csv) and [per-step counts](../reports/forward_lidar/fusion_counts.csv) are enough to verify the summaries. Recomputing the original ray intersections requires the original archive and scene.

```bash
python3 - <<'PY'
from collections import Counter
from pathlib import Path
import csv

root = Path("docs/reports/forward_lidar")
def rows(name):
    with (root / name).open(newline="") as stream:
        return list(csv.DictReader(stream))

paths = rows("fusion_path.csv")
counts = rows("fusion_counts.csv")
for method in ("first", "multiframe", "near20"):
    hits = Counter(r["first_hit"] for r in paths if r["fusion"] == method)
    treads = sum(int(r["top"]) for r in counts if r["fusion"] == method)
    print(method, hits["bottom"], "underside hits out of", sum(hits.values()), "samples,", treads, "tread points")

step = rows("fusion_step.csv")
for surface in ("top", "bottom"):
    points = [r for r in step if r["surface"] == surface]
    print(surface, sum(p["near20_status"] == "kept" for p in points), "kept out of", len(points))
PY
```

Expected underside counts are 76, 86 and 89 out of 100 per map. The last two lines should report 9 of 254 and 284 of 369.

## Body clearance

The first two flights on the south map remained disconnected. On a different north ascent with a forward-facing vertical LiDAR at 0.70 m, the planner found all six adjacent-floor paths with the top of the cylindrical body model at 0.70 m. Raising the top to 0.92 m caused all six searches to fail. The body model used a 0.30 m radius and 0.20 m lateral margin. It cannot evaluate foot placement or changes in posture. [Fixed endpoint tests](../reports/forward_lidar/body_v3.csv)

## Automatic floor extraction

The [offline experiment](../../experiments/traversability/auto_floors.py) reads a single XYZ cloud. It requires no floor count, stair labels, waypoint route, ground-truth poses or user-specified endpoints. PCT computes a layered cost grid with 10 cm cells, 50 cm initial slice spacing and a 17 cm maximum step. NavLab checks body clearance and then looks for height peaks among traversable cells.

For each peak, the algorithm keeps a large four-connected region within ±15 cm. Peaks must be separated by 0.80 m and a component must cover at least 10 m². A possible top surface with insufficient overhead observations can go into `review`. Small landings may be missed. Outdoor ground can be part of the first floor.

The algorithm picks an interior cell far from each region's boundary. A* searches the full graph using two endpoints at a time. A floor 1 to 4 request can pass through floors 2 and 3 without visiting their test points. No endpoint is moved to rescue a failed request.

The [original eight full maps](../reports/auto_floors/results.json) all yielded four candidate floors, but only two supported both directions between the lowest and highest test points. They came from the same building. The later surveys below are separate tests.

## Changing the route

Two later recordings used an inverted LiDAR at 0.50 m, noisy IMU, Point-LIO, 5 cm voxels and the original `near20` filter. Both used automatic endpoints. The second route spent more time in the fourth-floor hall. Each map has its own estimated trajectory and grid alignment, so the comparison uses region totals.

| Measurement | North survey | North loops |
| --- | ---: | ---: |
| Empty cells after filtering in a selected 11,484-cell hall region | 30 | 0 |
| Hall region in largest connected component | 85.91% | 100.00% |
| Successful offline queries | 8/8 | 8/8 |
| Last-flight reference regions within 10 cm, per direction | 2/10 | 4/10 |

On the loops map, the end-to-end paths were 82.68 m up and 82.65 m down. Both passed the 17 cm adjacent-height limit. Across the three flights, the closest path height in each reference region was within 10 cm in 10/10, 11/11 and 4/10 regions respectively, in both directions. This height test is different from the return-source audit on the south route.

The nearest observed point in the body-height band was only about 0.44 mm beyond the 0.50 m horizontal exclusion radius. That is a margin in the fused cloud. It cannot establish clearance from an actual wall. The results show why coverage, path connectivity, support height and body clearance need separate checks.

[Repeat the experiment](workflows.md#automatic-floor-extraction) · [Survey measurements](../reports/auto_floors/survey.json) · [Loop measurements](../reports/auto_floors/loops.json) · [Full report (Chinese)](../reports/auto_floors/loops.md)
