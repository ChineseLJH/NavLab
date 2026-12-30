"""Audit failed endpoints and test two body heights separately from the original run."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'traversability'))
from north_body import Body, Pct, aligned_cloud, digest, evaluate


def diagnostic_targets(plan, targets):
    ends = []
    for target in targets:
        node = plan.select(target)
        if not isinstance(node, str):
            ends.append(target)
            continue
        x, y, z = target
        ids = np.argwhere((abs(plan.z-z) < .35) & (plan.cost <= plan.limit))
        xy = (ids[:, 1:]-plan.offset)*plan.r+plan.center
        delta = np.linalg.norm(xy-[x, y], axis=1)
        nearby = np.flatnonzero(delta <= 1.5)
        if not len(nearby):
            ends.append(node)
            continue
        score = delta+.1*abs(plan.z[tuple(ids.T)]-z)
        i = nearby[score[nearby].argmin()]
        ends.append([*xy[i], plan.z[tuple(ids[i])]])
        print(target, node, ends[-1], 'shift_m', delta[i], flush=True)
    return ends


def run(src, out, sdf):
    info = json.loads((src/'inputs.json').read_text())
    original = json.loads((src/'results.json').read_text())
    lib = Path('data/navigation/20261230_pct/astar.so')
    grid = src/'grid.npz'
    if (info['sha256'] != original['sha256'] or digest(grid) != original['grid_sha256']
            or digest(lib) != original['library_sha256']):
        raise ValueError('Different map, grid or search library')
    cloud = aligned_cloud(info)
    plan = Pct(grid, lib, body=Body(), cloud=cloud)
    for group in ('fixed', 'near'):
        for target in original[group]['targets']:
            x, y = np.rint((target[:2]-plan.center)/plan.r).astype(int)+plan.offset
            print(group, target, plan.select(target), plan.z[:, x, y], plan.cost[:, x, y])
    info['near']['ends'] = diagnostic_targets(plan, info['targets'])
    del plan
    for name, body in [('bottom17', Body()), ('bottom20', Body(bottom=.20))]:
        folder = out/name
        folder.mkdir(parents=True)
        evaluate(info, grid, cloud, lib, folder, body, sdf, version=6, exact_near=False)
        result = json.loads((folder/'results.json').read_text())
        print(name, result['near'], flush=True)
        for key, row in result['queries'].items():
            if key.startswith('near_'):
                print(key, row, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('src', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--sdf', type=Path)
    args = parser.parse_args()
    run(args.src, args.out, args.sdf)
