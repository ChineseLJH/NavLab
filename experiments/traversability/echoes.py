"""Record only raw 04 returns near the stairs for independent visibility checks."""
from pathlib import Path
import sys

import numpy as np
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import transform, xyz
from navlab_mapping.snapshots import messages


def extract(bag, truth, dest):
    times, poses = read_tum(truth)
    poses[:, :3] -= [-26, 6, .70]
    by_stamp = dict(zip(times, poses))
    frames, shots = [], []
    for stamp, cloud in messages(bag, '/lidar/points', PointCloud2):
        pose = by_stamp[stamp]
        local = xyz(cloud)
        x, y, z = transform(local, pose).T
        near = ((y > -10.5) & (y < .8) &
                (((abs(x-33.7) < 1.3) & (z > -.85) & (z < 1.25)) |
                 ((abs(x-47.8) < 1.3) & (z > .65) & (z < 4.1))))
        elev = np.arctan2(local[:, 2], np.hypot(local[:, 0], local[:, 1]))
        frames.append([stamp, len(local), np.degrees(elev.min()), np.degrees(elev.max())])
        shots.append(np.stack((x[near], y[near], z[near], np.full(near.sum(), stamp/1e9)),
                              axis=1).astype('f4'))
    if len(frames) != 2753:
        raise ValueError('Expected complete 04 bag')
    with dest.open('xb') as f:
        np.savez(f, shots=np.concatenate(shots), frames=np.array(frames))


if __name__ == '__main__':
    extract(*map(Path, sys.argv[1:]))
