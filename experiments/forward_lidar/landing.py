"""Trace retained map points at the third-floor turn to their original scans."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'traversability'))
from north_body import Body, Pct, aligned_cloud, check, digest
from navlab_mapping.saved import read_xyz, read_map
from navlab_mapping.recorder import transform


def trace(folder, cloud):
    run = Path(check(folder)['source_run'])
    track = np.loadtxt(folder/'frontend.tum')
    truth = np.loadtxt(run/'ground_truth.tum')
    truth = truth[np.searchsorted(truth[:, 0], track[:, 0])]
    np.testing.assert_array_equal(track[:, 0], truth[:, 0])
    truth[:, 1:4] -= [-26, 6, .7]
    # Recorder keeps one actual float32 XYZ per voxel, so use the exact bytes
    # in the unaligned map to identify the first contributing observation.
    region = (np.abs(cloud-[46.3, -13., 2.1]) < [.6, .5, .23]).all(axis=1)
    pending = {bytes(point): ref[2] for point, ref in zip(read_map(folder)[region], cloud[region])}
    rows = []
    for pose, gt in zip(track, truth):
        scan = read_xyz(run/'clouds'/f'{round(pose[0]*1e9)}.pcd')
        xyz = transform(scan, pose[1:]).astype('<f4')
        for i, key in enumerate(xyz.view('V12').ravel().tolist()):
            if key in pending:
                z = pending.pop(key)
                rows.append([pose[0], z, gt[3], transform(scan[i:i+1], gt[1:])[0, 2]])
        if not pending:
            break
    if pending or len(rows) != region.sum() or not rows:
        raise ValueError('Unmatched map points in third-floor turn')
    return np.asarray(rows)


def audit(src):
    info = json.loads((src/'inputs.json').read_text())
    result = json.loads((src/'results.json').read_text())
    lib = Path('data/navigation/20261230_pct/astar.so')
    grid = src/'grid.npz'
    if (digest(grid) != result['grid_sha256'] or digest(lib) != result['library_sha256']
            or info['sha256'] != result['sha256']):
        raise ValueError('Map, grid or library mismatch')
    cloud = aligned_cloud(info)
    plan = Pct(grid, lib, body=Body(), cloud=cloud)
    targets = [info['targets'][3], [45.04, -10.52, 2.15], [47.64, -10.22, 2.16], info['targets'][4]]
    nodes = [plan.select(t) for t in targets]
    if any(isinstance(n, str) for n in nodes):
        raise ValueError('Invalid landing probe')
    print(info['map'], 'F3 to turn, across turn, stairs to F4')
    for a, b in zip(nodes, nodes[1:]):
        print(a, b, plan.route(a, b)[0] is not None, flush=True)
    data = trace(Path('maps')/info['map'], cloud)
    for name, mask in [('from_below', data[:, 2] < data[:, 3]),
                       ('from_above', data[:, 2] >= data[:, 3])]:
        group = data[mask]
        yield [info['map'], name, len(group), group[:, 0].min(), group[:, 0].max(),
               *np.median(group[:, 1:], axis=0)]


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('plans', type=Path, nargs='+')
    args = parser.parse_args()
    rows = [row for src in args.plans for row in audit(src)]
    with args.output.open('x') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['map', 'view', 'points', 'start_s', 'end_s', 'map_z_median_m',
                         'sensor_truth_z_median_m', 'reprojected_z_median_m'])
        writer.writerows(rows)
