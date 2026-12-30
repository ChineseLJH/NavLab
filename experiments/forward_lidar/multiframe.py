"""Offline fusion for full-frame Point-LIO archives. No ground truth is read."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/navlab_mapping'))
from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.fusion import closer_support, frame_votes, representatives, votes
from navlab_mapping.recorder import write_pcd
from navlab_mapping.saved import read_xyz


def build(folder, out, voxel, thresholds, near=()):
    meta = check(folder)
    source = Path(meta['source_run'])
    stamps, _ = read_tum(source/'frontend.tum')
    # Match the recorder's original quaternion precision at voxel boundaries.
    poses = np.loadtxt(source/'frontend.tum', ndmin=2)[:, 1:]
    if (meta['source']['archive_stride'] != 1 or meta['source']['frontend'] != 'pointlio'
            or len(stamps) != len(poses) or digest(source/'frontend.tum') != meta['sha256']['frontend.tum']):
        raise ValueError('Expected matching full-frame Point-LIO archive')
    if not thresholds or min(thresholds) < 1 or any(not 1 <= pct <= 100 for pct in near):
        raise ValueError('Need positive frame thresholds and percentages in [1, 100]')
    out.mkdir(parents=True, exist_ok=False)
    keys, points, frames = frame_votes(source, stamps, poses, voxel)
    xyz, chosen, count, first = representatives(keys, points, frames)
    if voxel == meta['map_voxel']:
        # Verify the original first-hit occupancy, independent of file order.
        original = read_xyz(folder/'map.pcd')
        def sorted_rows(a):
            return a[np.lexsort(a.T)]
        np.testing.assert_array_equal(sorted_rows(points[first]), sorted_rows(original))
    np.savez(out/'support.npz', xyz=xyz, frame=chosen, count=count, first_frame=frames[first])
    info = dict(source=str(source), frames=len(stamps), original_map=str(folder/'map.pcd'),
                sha256=meta['sha256'], voxel_m=voxel, frame_votes=len(keys),
                occupied=len(count), method='measured_nearest_frame_mean', variants={})
    def save(name, keep, **details):
        if not keep.any():
            raise ValueError('No confirmed voxels')
        path = out/f'{name}.pcd'
        write_pcd(path, int(keep.sum()), [xyz[keep].astype('<f4').tobytes()])
        info['variants'][name] = dict(points=int(keep.sum()), sha256=digest(path), **details)

    for n in sorted(set(thresholds)):
        save(f'min{n}', count >= n, min_frames=n)
    if near:
        support = closer_support(xyz, chosen, count, poses)
        for pct in sorted(set(near)):
            save(f'near{pct}', count*100 >= pct*support, percent=pct,
                 range_factor=1.5, radius_m=.12, neighbors=32)
    (out/'fusion.json').write_text(json.dumps(info, indent=2)+'\n')
    print(info, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--voxel', type=float, default=.05)
    parser.add_argument('--frames', type=int, nargs='+', default=[1, 3, 5, 10])
    parser.add_argument('--near', type=int, nargs='+', default=[],
                        help='Also test relative support against closer measurements (percent)')
    args = parser.parse_args()
    build(args.map, args.out, args.voxel, args.frames, args.near)
