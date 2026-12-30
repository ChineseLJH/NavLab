"""Re-run Building on a fixed grid, keeping intermediate PCT costs for diagnostics."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from routes import Pct, run

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.saved import read_xyz


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def layer_ids(full, simplified):
    # Recover the exact source layer of each retained slice without altering PCT.
    indices = []
    for z in simplified:
        matches = [k for k, layer in enumerate(full)
                   if np.array_equal(np.where(layer > -1e6, layer, np.nan), z, equal_nan=True)]
        if len(matches) != 1:
            raise ValueError(f'Ambiguous PCT slice: {matches}')
        indices.append(matches[0])
    return indices


def experiment(root, out, maps):
    sys.path.insert(0, str(root/'deps/pct/tomography/scripts'))
    from tomogram import Tomogram
    import kernels
    helpers = kernels.utils_point
    kernels.utils_point = lambda *a: '#include <cupy/float16.cuh>\n' + helpers(*a)
    meta = json.loads((root/'tomograms/building.json').read_text())
    cfg = SimpleNamespace(**meta['params'])
    with np.load(root/'tomograms/building.npz') as data:
        center = data['center']
    dims = meta['shape'][1:]
    tomo = Tomogram(SimpleNamespace(map=cfg, trav=cfg))
    tomo.initMappingEnv(center, *dims, meta['slices'], cfg.ground_h + cfg.slice_dh)
    out.mkdir(parents=True, exist_ok=False)
    for name, path in maps.items():
        points = read_xyz(path)
        cost, _, _, ground, ceiling, _ = tomo.point2map(points)
        ids = layer_ids(tomo.layers_g.get(), ground)
        raw = tomo.trav_cost[ids].get()
        assert np.array_equal(tomo.inflated_cost[ids].get(), cost)
        info = dict(points=len(points), sha256=digest(path), slices=ids,
                    bounds=[points.min(0).tolist(), points.max(0).tolist()])
        (out/(name+'.json')).write_text(json.dumps(info, indent=2)+'\n')
        grid = dict(center=center, resolution=cfg.resolution, ground=ground.astype('f2'),
                    ceiling=ceiling.astype('f2'), cost=cost.astype('f2'))
        if name == 'front':
            with np.load(root/'tomograms/building.npz') as baseline:
                for key, value in grid.items():
                    np.testing.assert_array_equal(value, baseline[key])
        np.savez(out/(name+'_trace.npz'), z=ground, ceiling=ceiling, raw=raw,
                 grad=tomo.grad_mag_max[ids].get(), weights=tomo.inf_table.get(), inflated=cost)
        for suffix, values in [('', cost), ('_noinfl', raw)]:
            # Keep exactly the same surfaces. Gateways are rebuilt from the new costs.
            dst = out/(name+suffix+'.npz')
            grid['cost'] = values.astype('f2')
            np.savez(dst, **grid)
            run(Pct(dst, root/'astar.so'), out/(name+suffix))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('maps', nargs='+', help='name=path.pcd')
    args = parser.parse_args()
    experiment(args.root, args.out, {s.split('=',1)[0]: Path(s.split('=',1)[1]) for s in args.maps})
