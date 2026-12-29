"""Recover source offsets and separate evaluation labels for the 04 frontend map."""
import argparse
from pathlib import Path

import numpy as np

from navlab_mapping.catalog import check
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import VoxelMap, transform, xyz
from navlab_mapping.saved import read_map
from run import references


def generate(folder, out):
    from navlab_mapping.snapshots import messages
    from sensor_msgs.msg import PointCloud2

    meta = check(folder)
    if meta['source']['bag'] != 'bags/building_full_04' or meta['trajectory'] != 'frontend.tum':
        raise ValueError('Expected the 04 frontend map')
    points = read_map(folder)
    stamps, estimates = read_tum(folder / 'frontend.tum')
    truth = dict(zip(*read_tum(Path(meta['source_run']) / 'ground_truth.tum')))
    grid = VoxelMap(meta['map_voxel'])
    labels = {}
    ends = []
    index = 0
    for stamp, msg in messages(meta['source']['bag'], '/lidar/points', PointCloud2):
        if stamp < stamps[0]:
            continue
        if index >= len(stamps) or stamp != stamps[index] or stamp not in truth:
            raise ValueError(f'Unsynchronized frame {stamp}')
        pose = estimates[index]
        index += 1
        start = len(grid.grid)
        grid.insert(transform(xyz(msg), pose))
        stop = len(grid.grid)
        ends.append(stop)
        # The recorder appends only newly occupied voxels. Verify row identity
        # before associating any of those rows with this observation.
        added = np.frombuffer(grid.map_xyz, dtype='<f4', offset=start * 12).reshape(-1, 3).copy()
        if not np.allclose(added, points[start:stop], rtol=0, atol=1e-5):
            raise ValueError(f'Voxel order or coordinates differ at {stamp}')
        rotation = transform(np.eye(3), [0., 0., 0., *pose[3:]]).T
        world = transform((added - pose[:3]) @ rotation, truth[stamp])
        for key, mask in references(world, truth[stamp]).items():
            if key not in labels:
                labels[key] = np.zeros(len(points), dtype=bool)
            labels[key][start:stop] = mask
    if index != len(stamps) or len(grid.grid) != len(points):
        raise ValueError('Incomplete replay')
    with out.with_name('sources.npz').open('xb') as stream:
        np.savez_compressed(stream, map_sha256=meta['sha256']['map.pcd'],
                            trajectory_sha256=meta['sha256']['frontend.tum'], ends=ends)
    with out.open('xb') as stream:
        np.savez_compressed(stream, map_sha256=meta['sha256']['map.pcd'], **labels)
    print('verified', index, len(points), {k: int(v.sum()) for k, v in labels.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    generate(Path('maps/building_full/v001'), parser.parse_args().out)
