"""Compare raw grid paths on two frozen snapshots, without control or smoothing."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree

from avoidance import GOAL, plan
from grid import BLOCKED, FREE, HEIGHT, ORIGIN, RES, WIDTH, cells, sample


def geometry(path):
    steps = np.diff(path, axis=0)
    angles = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
    turns = abs(np.rad2deg(np.diff(angles)))
    return dict(points=len(path), length_m=float(np.linalg.norm(steps, axis=1).sum()),
                turns=int(np.sum(turns > 1e-5)), peak_deg=float(turns.max()),
                total_deg=float(turns.sum()))


def compare(grid, record, out, name):
    start = record['xy'][0]
    algorithms = ['astar', 'dijkstra', 'scipy']
    stats = {key: {} for key in algorithms}
    paths, times = {}, {key: [] for key in algorithms}
    for i in range(33):
        for key in algorithms[i%3:]+algorithms[:i%3]:
            begin = time.perf_counter_ns()
            path = plan(grid, start, GOAL, key, stats[key])
            elapsed = (time.perf_counter_ns()-begin)/1e6
            if i >= 3:
                times[key].append(elapsed)
            paths[key] = path
    if not np.allclose(paths['scipy'], record['xy'], atol=1e-7, rtol=0):
        raise ValueError('Snapshot did not reproduce the original plan')
    tree = cKDTree((np.argwhere(grid != FREE)[:, ::-1]+.5)*RES+ORIGIN)
    for key, path in paths.items():
        data = stats[key]
        if abs(data['weighted_m']-stats['scipy']['weighted_m']) > 1e-8:
            raise ValueError('Different optimum')
        data.update(**geometry(path), median_ms=float(np.median(times[key])),
                    p95_ms=float(np.percentile(times[key], 95)),
                    gap_m=float(tree.query(sample(path))[0].min()),
                    same_indices_as_scipy=int(sum(np.array_equal(a, b)
                                                 for a, b in zip(path, paths['scipy']))))
        np.savetxt(out/(name+'_'+key+'.csv'), path, delimiter=',')
    return dict(stamp=record['stamp'], start=start, stats=stats)


def run(folder, out):
    out.mkdir(parents=True, exist_ok=False)
    files = ['ground.pgm', 'plans.json', 'hits.csv']
    hashes = {k: sha256((folder/k).read_bytes()).hexdigest() for k in files}
    data = (folder/'ground.pgm').read_bytes().split(b'\n', 3)[-1]
    grid = np.frombuffer(data, np.uint8).reshape(HEIGHT, WIDTH)[::-1].copy()
    hits = np.loadtxt(folder/'hits.csv', delimiter=',')
    before, after = json.loads((folder/'plans.json').read_text())
    results = dict(version=1, input=str(folder), hashes=hashes, goal=GOAL.tolist())
    for name, record in [('initial', before), ('replan', after)]:
        x, y = cells(hits[hits[:, 0] <= record['stamp'], 1:]).T
        grid[y, x] = BLOCKED
        results[name] = compare(grid, record, out, name)
    (out/'results.json').write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    run(args.folder, args.out)
