"""Label each original 04 scan, then transfer labels to the exact v001 representatives."""
import argparse
import csv
import hashlib
from importlib.metadata import version
import json
from pathlib import Path

import numpy as np

from full_map import MAP, MAP_HASH, score
from methods import cloth, patchwork, plane
from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import transform, xyz
from navlab_mapping.saved import read_map
from run import measure


class Representatives:
    """Vectorized equivalent of VoxelMap.insert, retaining the input indices."""
    def __init__(self, points, leaf):
        self.points = points
        self.leaf = leaf
        self.low = np.floor(points.min(0) / leaf).astype(int) - 1
        high = np.floor(points.max(0) / leaf).astype(int) + 1
        self.used = np.zeros(high - self.low + 1, dtype=bool)
        self.stop = 0

    def append(self, world):
        cells = np.floor(world / self.leaf).astype(int) - self.low
        keys = np.ravel_multi_index(cells.T, self.used.shape)
        unique, first = np.unique(keys, return_index=True)
        idx = first[~self.used.flat[unique]]
        self.used.flat[unique] = True
        start = self.stop
        self.stop += len(idx)
        segment = slice(start, self.stop)
        if self.stop > len(self.points) or not np.allclose(
                self.points[segment], world[idx], rtol=0, atol=1e-5):
            raise ValueError(f'Map row mismatch at {start}')
        return segment, idx


def replay(out, library, reference):
    import CSF
    from navlab_mapping.snapshots import messages
    from sensor_msgs.msg import PointCloud2

    meta = check(MAP)
    if meta['sha256']['map.pcd'] != MAP_HASH or meta['source']['bag'] != 'bags/building_full_04':
        raise ValueError('Expected Point-LIO 04 v001')
    points = read_map(MAP)
    stamps, poses = read_tum(MAP / 'frontend.tum')
    reps = Representatives(points, meta['map_voxel'])
    height = .70
    methods = dict(pcl=plane(library, height), patchwork=patchwork(height), csf=lambda p: cloth(p, CSF))
    masks = {k: np.zeros(len(points), dtype=bool) for k in methods}
    out.mkdir(parents=True, exist_ok=False)
    timings = []
    for stamp, msg in messages(meta['source']['bag'], '/lidar/points', PointCloud2):
        if stamp < stamps[0]:
            continue
        i = len(timings)
        if i >= len(stamps) or stamp != stamps[i]:
            raise ValueError(f'Unpaired scan at {stamp}')
        body = xyz(msg)
        pose = poses[i]
        aligned = transform(body, [0., 0., 0., *pose[3:]])
        scan = np.ascontiguousarray(aligned, dtype=np.float32)
        results = {name: measure(fn, scan) for name, fn in methods.items()}
        segment, idx = reps.append(aligned + pose[:3])
        row = dict(stamp_ns=stamp, points=len(scan), added=len(idx))
        for name, (mask, ms) in results.items():
            masks[name][segment] = mask[idx]
            row[name + '_ms'] = ms
            row[name + '_ground'] = int(mask.sum())
        timings.append(row)
        if len(timings) % 250 == 0:
            print(len(timings), reps.stop, flush=True)
    if len(timings) != len(stamps) or reps.stop != len(points):
        raise ValueError('Incomplete 04 reconstruction')
    rows = {}
    for name, mask in masks.items():
        times = [t[name + '_ms'] for t in timings]
        rows[name] = dict(ground=int(mask.sum()), hits={}, p50_ms=float(np.median(times)),
                          p95_ms=float(np.percentile(times, 95)), over_100ms=sum(t > 100 for t in times),
                          mask_sha256=hashlib.sha256(np.packbits(mask)).hexdigest())
    report = dict(schema='navlab.ground.v1', method='pcl', frame='map',
                  parameters=dict(sensor_height_m=height, library_sha256=digest(library)),
                  map=meta['id'], files=meta['sha256'], frames=len(stamps), points=len(points),
                  observations=sum(t['points'] for t in timings), results=rows,
                  packages={p: version(p) for p in ['pypatchworkpp', 'cloth-simulation-filter']})
    if reference:
        report['reference_sha256'] = digest(reference)
        report['reference_points'] = score(reference, meta['sha256'], masks, rows)
    with (out / 'timing.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(timings[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(timings)
    np.savez_compressed(out / 'masks.npz', **masks)
    (out / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('library', type=Path)
    parser.add_argument('--reference', type=Path, help='04 map evaluation masks, only read after replay')
    replay(**vars(parser.parse_args()))
