"""Feed the GLIM GPU pipeline ordered snapshot scans and IMU in two bounded bag passes."""
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess

import numpy as np
from sensor_msgs.msg import Imu, PointCloud2

from .recorder import xyz
from .snapshots import messages


def run_glim(bag, out, limit, meta):
    cfg = out / 'glim_config'
    cfg.mkdir()
    config = {'global': {}}
    for name in ('logging', 'preprocess', 'odometry_gpu', 'sub_mapping_gpu', 'global_mapping_gpu', 'sensors'):
        source = Path(os.environ.get('NAVLAB_GLIM_ROOT') or 'build/glimdeps/root') / 'opt/ros/jazzy/share/glim/config'
        if name == 'sensors':
            source = Path('src/navlab_localization/config/glim')
        filename = f'config_{name}.json'
        shutil.copyfile(source / filename, cfg / filename)
        config['global']['config_' + name.removesuffix('_gpu')] = filename
    (cfg / 'config.json').write_text(json.dumps(config, indent=2))
    imu = messages(bag, '/lidar/imu', Imu)
    sample = next(imu, None)
    cmd = ['build/navlab_offline/glim_native', cfg, out / 'glim']
    with (out / 'glim.log').open('x') as log, subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT) as proc:
        count = 0
        for stamp, msg in messages(bag, '/lidar/points', PointCloud2):
            batch = []
            while sample and sample[0] <= stamp:
                t, m = sample
                a, w = m.linear_acceleration, m.angular_velocity
                batch.append((t * 1e-9, a.x, a.y, a.z, w.x, w.y, w.z))
                sample = next(imu, None)
            if not batch or t != stamp or not np.isfinite(batch).all():
                raise ValueError(f'Missing synchronized IMU at {stamp}')
            points = xyz(msg)
            if not len(points):
                raise ValueError('Empty scan')
            proc.stdin.write(struct.pack('<3q', stamp, len(batch), len(points)))
            proc.stdin.write(np.asarray(batch, dtype='<f8').tobytes())
            proc.stdin.write(points.astype('<f4', copy=False).tobytes())
            count += 1
            if limit and count >= limit:
                break
        proc.stdin.write(bytes(24))
    if proc.returncode:
        raise RuntimeError(f'GLIM exited with {proc.returncode}, see {log.name}')
    meta['glim_input_frames'] = count
    return out / 'glim/traj_lidar.txt'
