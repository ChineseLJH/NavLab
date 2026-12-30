"""Rebuild one PCT grid from a north ascent map and repeat the v3 requests."""
import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'traversability'))
from footprint import Body
from north_body import aligned_cloud, evaluate
from navlab_mapping.catalog import check
from mounting import add_mount


def run(out, sdf, pitch_deg=180):
    mount = {180: 'inverted', 90: 'vertical_forward'}.get(pitch_deg, f'tilt{pitch_deg}deg')
    meta = check(Path('maps')/f'building_full_north_{mount}_ascent_noisy/v001')
    info = dict(map=meta['id'], sha256=meta['sha256'])
    evaluate_grid(out, sdf, info, aligned_cloud(info), version=5 if pitch_deg == 180 else 6)


def evaluate_grid(out, sdf, info, cloud, version):
    root = Path('data/navigation/20261230_pct')
    sys.path.insert(0, str(root/'deps/pct/tomography/scripts'))
    from tomogram import Tomogram
    import kernels
    helpers = kernels.utils_point
    kernels.utils_point = lambda *a: '#include <cupy/float16.cuh>\n' + helpers(*a)

    # The old grid supplies only the grid origin, preset and fixed test cases.
    old = Path('data/north/planning/ascent')
    with np.load(old/'grid.npz') as archive:
        center = archive['center']
    cases = json.loads((old/'result.json').read_text())
    cfg = SimpleNamespace(**cases['params'])
    info.update(params=cases['params'], targets=cases['targets'],
                fixed={}, near={'ends': cases['near']['ends']})
    for group in ('fixed', 'near'):
        info[group].update({k: None for k in cases[group] if k != 'ends'})
    p = np.ascontiguousarray(cloud, dtype='f4')
    dims = 2*np.ceil(abs(p[:, :2]-center).max(0)/cfg.resolution).astype(int)+4
    layers = int(np.ceil((p[:, 2].max()-cfg.ground_h)/cfg.slice_dh))
    tomo = Tomogram(SimpleNamespace(map=cfg, trav=cfg))
    tomo.initMappingEnv(center, *dims, layers, cfg.ground_h+cfg.slice_dh)
    cost, _, _, ground, ceiling, _ = tomo.point2map(p)
    out.mkdir(parents=True, exist_ok=False)
    grid = out/'grid.npz'
    np.savez(grid, center=center, resolution=cfg.resolution, cost=cost.astype('f2'),
             ground=ground.astype('f2'), ceiling=ceiling.astype('f2'))
    (out/'inputs.json').write_text(json.dumps(info, indent=2)+'\n')
    # Requests come from a different map. Apply the usual 10 cm Z tolerance.
    evaluate(info, grid, cloud, root/'astar.so', out, Body(), sdf,
             version=version, exact_near=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--sdf', type=Path, help='Only used to audit cylinders after planning')
    add_mount(parser)
    args = parser.parse_args()
    run(args.out, args.sdf, args.pitch_deg)
