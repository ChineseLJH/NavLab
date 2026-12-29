"""BuildingFull v001 static planning experiment, not a general terrain classifier."""
from pathlib import Path
import json
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.catalog import check
from navlab_mapping.saved import read_map

ORIGIN = (-7., -23.)
RES = 0.1
WIDTH, HEIGHT = 660, 340
GROUND = -0.67
UNKNOWN, FREE, BLOCKED = 205, 254, 0
START = (0.05, 0.05)
GOALS = {'entrance': (33.05, 0.85), 'detour': (28.05, -11.95),
         'pillar': (15.05, 1.05), 'unknown': (41.05, -5.95)}


def cells(xy):
    return np.floor((np.asarray(xy) - ORIGIN) / RES).astype(int)


def project(points):
    xy = cells(points[:, :2])
    if np.any(xy < 0) or np.any(xy >= [WIDTH, HEIGHT]):
        raise ValueError('Unexpected map bounds')
    key = xy[:, 1] * WIDTH + xy[:, 0]
    dz = points[:, 2].astype(float) - GROUND

    def hits(mask):
        return np.bincount(key[mask], minlength=HEIGHT * WIDTH).reshape(HEIGHT, WIDTH) > 0

    ground = hits(np.abs(dz) <= 0.09)
    obstacle = hits((dz >= 0.12) & (dz <= 0.92))
    grid = np.full(ground.shape, UNKNOWN, dtype=np.uint8)
    grid[ground] = FREE
    grid[obstacle] = BLOCKED
    return grid


def generate(out):
    folder = Path('maps/building_full/v001')
    info = check(folder)
    if info['sha256']['map.pcd'] != '66144c707df6a81301d0071213dd1dcfb5191280b25fb0b0940eb990a2299b40':
        raise ValueError('Height bands are specific to the tested v001')
    points = read_map(folder)
    grid = project(points)
    out.mkdir(parents=True, exist_ok=False)
    with (out / 'ground.pgm').open('xb') as f:
        f.write(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode())
        f.write(grid[::-1].tobytes())
    (out / 'ground.yaml').write_text(
        f'image: ground.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    counts = {name: int((grid == value).sum()) for name, value in
              [('free', FREE), ('blocked', BLOCKED), ('unknown', UNKNOWN)]}
    result = dict(map=info['id'], sha256=info['sha256'], points=len(points),
                  origin=ORIGIN, resolution=RES, counts=counts)
    (out / 'grid.json').write_text(json.dumps(result, indent=2) + '\n')
    print(counts)
    return grid, result


def replay_start(folder, metadata):
    """Use a measured 03 pose only at an accepted registration update."""
    from navlab_mapping.catalog import digest
    from navlab_mapping.offline import read_tum

    info = json.loads((folder / 'results.json').read_text())
    if (info['map'] != metadata['map'] or info['sha256'] != metadata['sha256']
            or info['bag'] != 'bags/building_full_03' or info['init'] != '3d_bbs'
            or info['frontend'] != 'pointlio' or info['frames'] != ['odom', 'base_link']):
        raise ValueError('Expected Point-LIO 03 localization on the same 04 map')
    stamp = 50_700_000_000
    updates = [json.loads(s) for s in (folder / 'gicp.jsonl').read_text().splitlines()]
    if [u['status'] for u in updates if u['stamp_ns'] == stamp] != ['accepted']:
        raise ValueError('Missing or rejected GICP update')
    path = folder / 'gicp.tum'
    stamps, poses = read_tum(path)
    pose = poses[stamps.index(stamp)]
    return dict(bag=info['bag'], stamp_ns=stamp, xyz_xyzw=pose.tolist(), tum_sha256=digest(path))


def at(grid, xy):
    ij = cells(xy)
    if np.any(ij < 0) or np.any(ij >= grid.shape[::-1]):
        raise ValueError('Out of bounds')
    return grid[ij[..., 1], ij[..., 0]]


STEP = 0.01


def sample(line):
    parts = [np.linspace(a, b, int(np.ceil(np.linalg.norm(b - a) / STEP)) + 1)
             for a, b in zip(line[:-1], line[1:])]
    return np.concatenate(parts)


def clearance(grid, value, samples):
    """Minimum distance between sampled centres and closed grid squares."""
    from scipy.spatial import cKDTree

    centres = (np.argwhere(grid == value)[:, ::-1] + 0.5) * RES + ORIGIN
    tree = cKDTree(centres)
    # A square can improve the nearest-centre bound by at most half a diagonal.
    radius = tree.query(samples)[0].min() + RES / np.sqrt(2)
    pairs = cKDTree(samples).sparse_distance_matrix(tree, radius, output_type='ndarray')
    delta = np.abs(samples[pairs['i']] - centres[pairs['j']])
    return float(np.linalg.norm(np.maximum(delta - RES / 2, 0), axis=1).min())
