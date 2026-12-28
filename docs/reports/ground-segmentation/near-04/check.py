"""Offline range audit of raw BuildingFull 04 scans, before voxel selection."""
import argparse
import json
from pathlib import Path

import numpy as np

from full_map import MAP, MAP_HASH
from methods import plane
from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import transform, xyz
from run import references


def audit(library, out):
    from navlab_mapping.snapshots import messages
    from sensor_msgs.msg import PointCloud2

    meta = check(MAP)
    bag = meta['source']['bag']
    if meta['sha256']['map.pcd'] != MAP_HASH or bag != 'bags/building_full_04':
        raise ValueError('Expected BuildingFull 04 v001')
    stamps, poses = read_tum(MAP / 'frontend.tum')
    truth_path = Path(meta['source_run']) / 'ground_truth.tum'
    truth = dict(zip(*read_tum(truth_path)))
    segment = plane(library, .70)
    stats = {}
    frames = count = 0
    for t, msg in messages(bag, '/lidar/points', PointCloud2):
        if t < stamps[0]:
            continue
        if frames >= len(stamps) or stamps[frames] != t or t not in truth:
            raise ValueError(f'Unexpected frame {t}')
        body = xyz(msg)
        aligned = transform(body, [0., 0., 0., *poses[frames, 3:]])
        ground = segment(np.ascontiguousarray(aligned, dtype=np.float32))
        frames += 1
        count += len(body)
        # Evaluate only after segmentation. Range is horizontal in world axes.
        pose = truth[t]
        world = transform(body, pose)
        radius2 = (world[:, 0]-pose[0])**2 + (world[:, 1]-pose[1])**2
        groups = references(world, pose)
        groups['all_returns'] = np.ones(len(body), dtype=bool)
        for name, mask in groups.items():
            row = stats.setdefault(name, dict(frames=0, min_m=None, bands={}))
            row['frames'] += 1
            r2 = radius2[mask]
            labels = ground[mask]
            if len(r2):
                nearest = float(np.sqrt(r2.min()))
                if row['min_m'] is None or nearest < row['min_m']:
                    row['min_m'] = nearest
            for band, lo, hi in [('0-2', 0, 2), ('2-5', 2, 5), ('5-8', 5, 8), ('8+', 8, np.inf)]:
                b = row['bands'].setdefault(band, dict(points=0, selected=0, frames=0))
                use = (r2 >= lo*lo) & (r2 < hi*hi)
                b['points'] += int(use.sum())
                b['selected'] += int((use & labels).sum())
                b['frames'] += int(use.any())
    if frames != len(stamps):
        raise ValueError('Incomplete 04 replay')
    data = dict(bag=bag, files=meta['sha256'], truth_sha256=digest(truth_path),
                frames=frames, observations=count, stats=stats)
    with out.open('x') as f:
        json.dump(data, f, indent=2)
        f.write('\n')
    print(frames, count)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library', type=Path)
    parser.add_argument('out', type=Path)
    audit(**vars(parser.parse_args()))
