"""Native KISS-SLAM pipeline. Run with the isolated wheel environment, without ROS."""
from importlib.metadata import distribution
import json
from pathlib import Path
import struct
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from kiss_slam.config import load_config
from kiss_slam.slam import KissSLAM


def save(path, times, poses):
    poses = np.asarray(poses)
    if poses.shape != (len(times), 4, 4) or not np.isfinite(poses).all():
        raise ValueError(f'Invalid KISS poses for {path.name}')
    quats = Rotation.from_matrix(poses[:, :3, :3]).as_quat()
    with path.open('x') as f:
        for t, pose, q in zip(times, poses, quats, strict=True):
            sec, ns = divmod(t, 10**9)
            print(f'{sec}.{ns:09d}', *pose[:3, 3], *q, file=f)


def run(out, stream):
    sources = json.loads((out / 'sources.json').read_text())
    for package in ('kiss-icp', 'kiss-slam'):
        url = distribution(package).read_text('direct_url.json')
        if not url:
            raise RuntimeError(f'{package} was not installed from a local wheel')
        origin = json.loads(url)
        wheel = Path(origin['url']).name
        digest = origin['archive_info']['hashes']['sha256']
        if sources['wheels'].get(wheel) != digest:
            raise RuntimeError(f'Unexpected {package} wheel, run prepare-backend kiss_slam')
    config = load_config(None)
    config.odometry.preprocessing.deskew = False
    config.odometry.registration.max_num_threads = 6
    (out / 'config.json').write_text(config.model_dump_json(indent=2))
    slam = KissSLAM(config)
    times = []
    while True:
        stamp, n = struct.unpack('<qq', stream.read(16))
        if n == 0:
            break
        points = np.frombuffer(stream.read(12 * n), '<f4').reshape(n, 3)
        slam.process_scan(points.astype(float), np.empty(0))
        times.append(stamp)
    if len(times) < 2:
        raise ValueError('KISS-SLAM requires at least two scans')
    slam.generate_new_node()
    slam.local_map_graph.erase_last_local_map()
    maps = list(slam.local_map_graph.local_maps())
    # Each new local trajectory starts at the previous endpoint. Chain the
    # unoptimized local poses, counting this common boundary exactly once.
    before = []
    origin = np.eye(4)
    for i, local in enumerate(maps):
        before.extend(origin @ pose for pose in local.local_trajectory[int(i > 0):])
        origin = origin @ local.local_trajectory[-1]
    save(out / 'before.tum', times, before)
    save(out / 'coarse.tum', times, slam.poses)
    slam.optimizer.write_graph(str(out / 'local.g2o'))
    poses, graph = slam.fine_grained_optimization()
    save(out / 'after.tum', times, poses)
    graph.write_graph(str(out / 'trajectory.g2o'))
    stats = dict(frames=len(times), submaps=len(maps), closures=slam.get_closures())
    (out / 'stats.json').write_text(json.dumps(stats, default=int, indent=2) + '\n')


if __name__ == '__main__':
    run(Path(sys.argv[1]), sys.stdin.buffer)
