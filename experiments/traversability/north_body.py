"""Run bidirectional hard-clearance queries on one archived north map."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from footprint import Body, sweep
from routes import Pct

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.catalog import check, digest
from navlab_mapping.saved import read_map

# v1 grid is already in the 04 reference frame. A grid from a different
# alignment cannot be paired with the XYZ cloud below.
GRID_SHA256 = '194f77c219f503087cd39897718f25a673a00149df774660d0fab62b2f048988'


def aligned_cloud(info):
    folder = Path('maps') / info['map']
    meta = check(folder)
    if meta['sha256'] != info['sha256']:
        raise ValueError('Map does not match the archived PCT input')
    a = np.loadtxt(folder/'frontend.tum')[0]
    truth = np.loadtxt(Path(meta['source_run'])/'ground_truth.tum')
    g, = truth[truth[:, 0] == a[0]]
    rot = Rotation.from_quat(g[4:]) * Rotation.from_quat(a[4:]).inv()
    return rot.apply(read_map(folder) - a[1:4]) + g[1:4] - [-26, 6, .7]


def run(folder, lib, out, body, sdf):
    info = json.loads((folder/'result.json').read_text())
    if info['map'] != 'building_full_north_vertical_forward_ascent_noisy/v001':
        raise ValueError('Expected the uphill north v001 map')
    grid = folder/'grid.npz'
    if digest(grid) != GRID_SHA256:
        raise ValueError('Expected the archived v1 north ascent grid')
    cloud = aligned_cloud(info)
    out.mkdir(parents=True, exist_ok=False)
    evaluate(info, grid, cloud, lib, out, body, sdf, version=3, exact_near=True)


def evaluate(info, grid, cloud, lib, out, body, sdf, *, version, exact_near):
    plan = Pct(grid, lib, body=body, cloud=cloud)
    result = dict(version=version, map=info['map'], sha256=info['sha256'], body_m=asdict(body),
                  grid_sha256=digest(grid), library_sha256=digest(lib), queries={})
    for group in ('fixed', 'near'):
        # Reuse even the diagnostic endpoints verbatim. No replacement on failure.
        targets = info['targets'] if group == 'fixed' else info[group]['ends']
        nodes = [plan.select(p) if not isinstance(p, str) else p for p in targets]
        if group == 'near' and exact_near:
            for target, node in zip(targets, nodes):
                if not isinstance(node, str) and plan.z[node] != target[2]:
                    raise ValueError('Diagnostic target height changed')
        result[group] = dict(targets=targets, nodes=[n if isinstance(n, str) else list(map(int, n))
                                                    for n in nodes])
        for key in info[group]:
            if key == 'ends':
                continue
            i, j = map(int, key.split('to'))
            a, b = nodes[i], nodes[j]
            name = group + '_' + key
            row = result['queries'][name] = {}
            if isinstance(a, str) or isinstance(b, str):
                row['status'] = 'invalid_endpoint'
                continue
            path, _ = plan.route(a, b)
            if path is None:
                row['status'] = 'no_valid_path'
                continue
            dist = sweep(path, plan.tree, body, max(1., body.reach)).min()
            row.update(status='found', length_m=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                       max_step_m=float(abs(np.diff(path[:, 2])).max()),
                       cloud_gap_m=float(dist-body.radius) if np.isfinite(dist) else None)
            np.savetxt(out/(name+'.csv'), path, delimiter=',', header='x,y,z', comments='', fmt='%.17g')
    # Simulator geometry is only read after all searches have finished.
    if sdf:
        from audit import cylinders, clearance
        objects = cylinders(sdf)
        result['sdf_sha256'] = digest(sdf)
        for name, row in result['queries'].items():
            if row['status'] == 'found':
                path = np.loadtxt(out/(name+'.csv'), delimiter=',', skiprows=1)
                row['cylinder_gap_m'] = clearance(path, objects, body.radius)
    (out/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--folder', type=Path, default=Path('data/north/planning/ascent'))
    parser.add_argument('--lib', type=Path, default=Path('data/navigation/20261230_pct/astar.so'))
    parser.add_argument('--sdf', type=Path, help='Optional post-search cylinder audit')
    for key, value in asdict(Body()).items():
        parser.add_argument('--'+key, type=float, default=value, help='metres')
    args = parser.parse_args()
    run(args.folder, args.lib, args.out, Body(args.radius, args.margin, args.bottom, args.top), args.sdf)
