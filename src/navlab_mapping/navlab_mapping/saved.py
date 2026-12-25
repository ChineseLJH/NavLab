"""Read the binary XYZ format exported by Recorder, without changing the run."""
import json
from pathlib import Path

import numpy as np


def read_map(folder):
    return read_xyz(Path(folder) / 'map.pcd')


def read_xyz(path):
    with path.open('rb') as f:
        header = {}
        for _ in range(32):
            key, _, value = f.readline(1024).decode('ascii').strip().partition(' ')
            header[key] = value
            if key == 'DATA':
                break
        offset = f.tell()
    if any(header.get(k) != v for k, v in [('FIELDS', 'x y z'), ('DATA', 'binary'),
                                           ('TYPE', 'F F F'), ('SIZE', '4 4 4'), ('COUNT', '1 1 1')]):
        raise ValueError(f'Expected a NavLab binary XYZ map: {path}')
    count = int(header['POINTS'])
    if count <= 0 or path.stat().st_size != offset + 12 * count:
        raise ValueError(f'Empty or incomplete map: {path}')
    return np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(count, 3))


def saved_frame(folder):
    manifest = Path(folder) / 'run.json'
    if manifest.exists():
        return json.loads(manifest.read_text()).get('map_frame', 'odom')
    return 'odom'
