"""04 PCT Building preset and single-parameter controls. No ROS or Open3D."""
import argparse
import json
from pathlib import Path
import sys
from time import perf_counter
from types import SimpleNamespace

import numpy as np
import cupy as cp

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.catalog import check
from navlab_mapping.saved import read_map

MAP = Path('maps/building_full/v001')
VARIANTS = dict(building={}, low_step=dict(step_max=.10), high_step=dict(step_max=.20),
                support=dict(standable_ratio=.50), clearance=dict(interval_min=.92, interval_free=1.07),
                coarse=dict(resolution=.15), grid20=dict(resolution=.20),
                grid25=dict(resolution=.25), grid30=dict(resolution=.30),
                thin=dict(slice_dh=.25), thin20=dict(slice_dh=.25, resolution=.20))


def generate(root, out, variants):
    meta = check(MAP)
    if meta['sha256']['map.pcd'] != '66144c707df6a81301d0071213dd1dcfb5191280b25fb0b0940eb990a2299b40':
        raise ValueError('Expected BuildingFull 04 v001')
    p = np.asarray(read_map(MAP))
    sys.path.insert(0, str(root / 'deps/pct/tomography/scripts'))
    from tomogram import Tomogram
    # CuPy 14 only forward-declares float16 for float32 kernel inputs.
    import kernels
    point_helpers = kernels.utils_point
    kernels.utils_point = lambda *a: '#include <cupy/float16.cuh>\n' + point_helpers(*a)

    low, high = p.min(axis=0), p.max(axis=0)
    center = (low[:2]+high[:2])/2
    out.mkdir(parents=True, exist_ok=False)
    for name in variants:
        params = dict(resolution=.10, ground_h=-.67, slice_dh=.5, kernel_size=7,
                      interval_min=.50, interval_free=.65, slope_max=.40, step_max=.17,
                      standable_ratio=.20, cost_barrier=50., safe_margin=.4, inflation=.2)
        params.update(VARIANTS[name])
        cfg = SimpleNamespace(**params)
        dims = np.ceil((high[:2]-low[:2])/cfg.resolution).astype(int) + 4
        layers = int(np.ceil((high[2]-cfg.ground_h)/cfg.slice_dh))
        tomo = Tomogram(SimpleNamespace(map=cfg, trav=cfg))
        tomo.initMappingEnv(center, *dims, layers, cfg.ground_h+cfg.slice_dh)
        times = []
        for i in range(4):
            start = perf_counter()
            cost, _, _, ground, ceiling, gpu = tomo.point2map(p)
            times.append((perf_counter()-start)*1e3)
        np.savez(out/(name+'.npz'), center=center, resolution=cfg.resolution,
                 cost=cost.astype('f2'), ground=ground.astype('f2'), ceiling=ceiling.astype('f2'))
        result = dict(name=name, params=params, sha256=meta['sha256'], shape=cost.shape,
                      slices=layers, points=len(p), cupy=cp.__version__, numpy=np.__version__,
                      pool_mib=cp.get_default_memory_pool().total_bytes()/2**20,
                      times_ms=times, median_ms=float(np.median(times[1:])), gpu_last_ms=gpu)
        print(name, cost.shape, result['median_ms'], flush=True)
        (out/(name+'.json')).write_text(json.dumps(result,indent=2)+'\n')
        del tomo
        cp.get_default_memory_pool().free_all_blocks()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('variants', nargs='*')
    args = parser.parse_args()
    generate(args.root, args.out, args.variants or VARIANTS)
