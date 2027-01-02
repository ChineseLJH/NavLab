"""Offline graph optimization and optional HBA on matched body-frame scans."""
import argparse
from datetime import datetime
from decimal import Decimal
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from .i18n import tr
from .catalog import partial_run
from .recorder import VoxelMap, transform, write_pcd, xyz
from .saved import read_xyz


def read_tum(path):
    poses = {}
    for line in path.read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        stamp, *fields = line.split()
        t = int((Decimal(stamp) * 10**9).to_integral_value())
        if t < 0 or (poses and t <= next(reversed(poses))):
            raise ValueError(tr('Invalid timestamp order at {0}').format(stamp))
        poses[t] = list(map(float, fields))
    return list(poses), checked(list(poses.values()), len(poses))


def checked(rows, count):
    a = np.asarray(rows, dtype=float)
    if not count or a.shape != (count, 7) or not np.isfinite(a).all():
        raise ValueError(tr('Expected {0} finite poses with seven components').format(count))
    norms = np.linalg.norm(a[:, 3:], axis=1)
    if np.any(abs(norms - 1) > 1e-4):
        raise ValueError(tr('Invalid pose quaternion'))
    a[:, 3:] /= norms[:, None]
    return a


def save_tum(path, stamps, poses):
    with path.open('x') as f:
        for t, p in zip(stamps, poses, strict=True):
            sec, ns = divmod(t, 10**9)
            print(f'{sec}.{ns:09d}', *p, file=f)


def select(trajectory, selected):
    stamps, poses = trajectory
    if selected is None:
        return stamps, poses
    index = {t: i for i, t in enumerate(stamps)}
    if not selected or any(b <= a for a, b in zip(selected, selected[1:])):
        raise ValueError(tr('Expected strictly increasing selection'))
    try:
        return selected, poses[[index[t] for t in selected]]
    except KeyError as e:
        raise ValueError(tr('Missing selected pose at {0}').format(e.args[0])) from e


def archived(folder, out, meta, selected=None, sample_stride=None):
    run = json.loads((folder / 'run.json').read_text())
    stride = run.get('archive_stride', 0)
    if (run.get('status') != 'complete' and not partial_run(run)) or stride <= 0 or 'received' not in run:
        raise ValueError(tr('Requires a completed frontend run with archive_stride:=N (N > 0)'))
    if run.get('status') == 'interrupted':
        meta['partial_simulation'] = True
    stamps, poses = read_tum(folder / 'frontend.tum')
    if len(stamps) != run['paired'] or run['received'] != run['paired']:
        raise ValueError(tr('Unpaired frontend archive'))
    meta.update(frontend=run['frontend'], frames=run['frames'], archive_stride=stride,
                bag=run['bag'], input_run=str(folder), extrinsic=run['extrinsic'])
    if sample_stride is not None:
        if sample_stride <= 0 or sample_stride % stride:
            raise ValueError(tr('Requested sampling does not match the archived clouds'))
        stride = meta['sample_stride'] = sample_stride
    stamps, poses = select((stamps[::stride], poses[::stride]), selected)
    for i, t in enumerate(stamps):
        cloud = folder / 'clouds' / f'{t}.pcd'
        if not np.isfinite(read_xyz(cloud)).all():
            raise ValueError(tr('Nonfinite points in {0}').format(cloud))
        (out / 'pcd' / f'{i}.pcd').symlink_to(os.path.relpath(cloud.resolve(), out / 'pcd'))
    return stamps, poses


def native(bag, trajectory, stride, out, meta, selected=None):
    # Gazebo snapshots only. Sensor and body coincide, no pointwise deskew.
    from sensor_msgs.msg import PointCloud2
    from .snapshots import messages

    stamps, poses = select(read_tum(trajectory), selected)
    stamps = stamps[::stride]
    i = 0
    for t, msg in messages(bag, '/lidar/points', PointCloud2):
        if t < stamps[i]:
            continue
        if t != stamps[i]:
            raise ValueError(tr('No exact cloud for native timestamp {0}').format(stamps[i]))
        points = xyz(msg)
        if not len(points):
            raise ValueError(tr('Empty cloud at {0}').format(t))
        write_pcd(out / 'pcd' / f'{i}.pcd', len(points), [points.astype('<f4').tobytes()])
        i += 1
        if i == len(stamps):
            break
    if i != len(stamps):
        raise ValueError(tr('Only {0}/{1} native poses matched').format(i, len(stamps)))
    meta.update(bag=str(bag), trajectory=str(trajectory), archive_stride=stride,
                frames=['map', 'base_link'], extrinsic='Gazebo snapshot, identity')
    return stamps, poses[::stride]


def rebuild(folder, poses, voxel, name):
    grid = VoxelMap(voxel)
    for i, pose in enumerate(poses):
        body = read_xyz(folder / 'pcd' / f'{i}.pcd')
        grid.insert(transform(body, pose))
    write_pcd(folder / name, len(grid.grid), [grid.map_xyz])
    return len(grid.grid)


def run_native(name, bag, out, limit, meta):
    from .glim_native import run_glim
    from .kiss_native import run_kiss
    start = time.monotonic()
    runner = {'glim': run_glim, 'kiss_slam': run_kiss}[name]
    path = runner(bag, out, limit, meta)
    meta['native_seconds'] = time.monotonic() - start
    return path


def run(args, out, meta, selected=None, seed=None, sample_stride=None):
    if seed is not None:
        # Reuse the finished backend's poses and exact scan order for a separate HBA stage.
        prior = json.loads((seed / 'run.json').read_text())
        if (not args.hba or args.backend != 'none' or args.native or selected is not None
                or prior['status'] not in ('complete', 'limited') or prior['hba']):
            raise ValueError(tr('Expected a completed backend before HBA'))
        stamps, poses = read_tum(seed / 'optimized.tum')
        if stamps != list(map(int, (seed / 'timestamps_ns.txt').read_text().split())):
            raise ValueError(tr('Backend timestamps do not match the saved scans'))
        (out / 'pcd').symlink_to(os.path.relpath(seed / 'pcd', out))
        meta.update({k: prior[k] for k in ('frontend', 'backend', 'bag', 'archive_stride', 'frames', 'extrinsic')})
        meta['input_run'] = str(seed)
        if 'sample_stride' in prior:
            meta['sample_stride'] = prior['sample_stride']
    else:
        (out / 'pcd').mkdir()
    if args.native:
        trajectory = args.trajectory
        if not trajectory:
            trajectory = run_native(args.native, args.input, out, args.frames, meta)
        stamps, poses = native(args.input, trajectory, args.stride, out, meta, selected)
        meta['frontend'] = args.native
    elif seed is None:
        stamps, poses = archived(args.input, out, meta, selected, sample_stride)
    count = len(stamps)
    if selected is not None:
        meta['selection'] = 'exact common timestamps from benchmark'
    meta['paired'] = count
    meta['map_frame'] = 'map' if args.native or args.hba or args.backend != 'none' else meta['frames'][0]
    if args.hba and count < 55:
        raise ValueError(tr('Two-layer HBA requires >=55 archived scans for 10 upper windows'))
    save_tum(out / 'frontend.tum', stamps, poses)
    np.savetxt(out / 'timestamps_ns.txt', stamps, fmt='%d')
    initial = poses
    bins = Path('build/navlab_offline').resolve()

    def invoke(name, *params):
        start = time.monotonic()
        with (out / (name + '.log')).open('x') as log:
            subprocess.run([bins / name, *params], cwd=out, stdout=log,
                           stderr=subprocess.STDOUT, check=True)
        meta[name + '_seconds'] = time.monotonic() - start

    if args.backend == 'rtabmap':
        if meta['frontend'] not in ('pointlio', 'dlio', 'fastlio2'):
            raise ValueError(tr('RTAB-Map expects FAST-LIO2, DLIO or Point-LIO'))
        params = json.loads(args.config.read_text())
        if any(len(str(x).split()) != 1 for pair in params.items() for x in pair):
            raise ValueError(tr('Expected single-token RTAB-Map parameters'))
        (out / 'rtab.params').write_text(''.join(f'{k} {v}\n' for k,v in params.items()))
        invoke('rtab')
        poses = checked(np.loadtxt(out / 'rtab.txt', ndmin=2), count)
        meta['closures'] = len((out / 'closures.csv').read_text().splitlines()) - 1
        save_tum(out / 'rtab.tum', stamps, poses)
        if args.hba:
            meta['rtab_points'] = rebuild(out, poses, args.voxel, 'rtab.pcd')
    if args.hba:
        # HBA writes back to pose.json, which is actually whitespace-separated wxyz.
        seed = out / 'pose.json'
        np.savetxt(seed, poses[:, [0, 1, 2, 6, 3, 4, 5]], fmt='%.17g')
        invoke('hba', '.', '2', '2')
        rows = np.loadtxt(seed, ndmin=2)
        if rows.shape != (count, 7):
            raise ValueError(tr('HBA output count or format mismatch'))
        poses = checked(rows[:, [0, 1, 2, 4, 5, 6, 3]], count)
        save_tum(out / 'hba.tum', stamps, poses)
    save_tum(out / 'optimized.tum', stamps, poses)
    meta['baseline_points'] = rebuild(out, initial, args.voxel, 'baseline.pcd')
    meta['points'] = rebuild(out, poses, args.voxel, 'map.pcd')
    write_pcd(out / 'trajectory.pcd', count, [poses[:, :3].astype('<f4').tobytes()])


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=tr('Offline graph optimization and optional HBA on matched body-frame scans.'))
    parser.add_argument('input', type=Path, help=tr('frontend archive or native Gazebo MCAP directory'))
    parser.add_argument('--backend', choices=['none', 'rtabmap'], default='none')
    parser.add_argument('--hba', action='store_true')
    parser.add_argument('--native', choices=['glim', 'kiss_slam'])
    parser.add_argument('--trajectory', type=Path, help=tr('native optimized TUM (Gazebo snapshots only)'))
    parser.add_argument('--frames', type=int, default=0, help=tr('limit native input to N scans'))
    parser.add_argument('--stride', type=int, default=1, help=tr('subsample native trajectory'))
    parser.add_argument('--voxel', type=float, default=0.05)
    parser.add_argument('--config', type=Path, default=Path('src/navlab_mapping/config/rtab.json'))
    parser.add_argument('--output', type=Path, default=Path('data/backend'))
    args = parser.parse_args(argv)
    if args.frames < 0 or (args.frames and (not args.native or args.trajectory)):
        parser.error(tr('--frames only applies when running a native system'))
    if (args.trajectory and not args.native) or (args.native and args.backend != 'none'):
        parser.error(tr('--trajectory requires --native. Native modes cannot use RTAB-Map.'))
    if args.stride < 1 or (args.stride != 1 and not args.native) or not 0 < args.voxel < float('inf'):
        parser.error(tr('Invalid voxel or stride (archive stride is fixed during recording)'))
    return args


def execute(args, out, selected=None, *, seed=None, partial=False, sample_stride=None):
    out.mkdir(parents=True)
    print(out, flush=True)
    meta = dict(status='running', backend=args.native or args.backend, hba=args.hba, map_voxel=args.voxel)
    if args.hba:
        meta.update(hba_layers=2, hba_threads=2)
    manifest = out / 'run.json'
    manifest.write_text(json.dumps(meta, indent=2))
    try:
        run(args, out, meta, selected, seed, sample_stride)
        meta['status'] = 'limited' if partial or meta.get('partial_simulation') else 'complete'
    except BaseException as e:
        meta.update(status='cancelled' if isinstance(e, KeyboardInterrupt) else 'failed', error=str(e))
        raise
    finally:
        manifest.write_text(json.dumps(meta, indent=2) + '\n')


def main():
    args = parse_args()
    execute(args, args.output.resolve() / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))


if __name__ == '__main__':
    main()
