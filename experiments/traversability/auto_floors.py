"""Estimate floor candidates and test their connectivity in a native XYZ map."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter1d, label
from scipy.signal import find_peaks

from footprint import Body
from routes import Pct

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.catalog import digest
from navlab_mapping.saved import read_xyz

ROOT = Path('data/navigation/20261230_pct')
PCT = dict(resolution=.10, slice_dh=.50, kernel_size=7, interval_min=.50,
           interval_free=.65, slope_max=.40, step_max=.17, standable_ratio=.20,
           cost_barrier=50., safe_margin=.40, inflation=.20)


def build_grid(points, root, path):
    sys.path.insert(0, str(root / 'deps/pct/tomography/scripts'))
    from tomogram import Tomogram
    import kernels

    low, high = points.min(axis=0), points.max(axis=0)
    center = (low[:2] + high[:2]) / 2
    cfg = SimpleNamespace(**PCT, ground_h=float(np.quantile(points[:, 2], .01)))
    dims = np.ceil((high[:2] - low[:2]) / cfg.resolution).astype(int) + 4
    layers = max(3, int(np.ceil((high[2] - cfg.ground_h) / cfg.slice_dh)))
    tomo = Tomogram(SimpleNamespace(map=cfg, trav=cfg))
    # CuPy 14 needs the half type declaration in the upstream kernel.
    helpers = kernels.utils_point
    kernels.utils_point = lambda *a: '#include <cupy/float16.cuh>\n' + helpers(*a)
    try:
        tomo.initMappingEnv(center, *dims, layers, cfg.ground_h + cfg.slice_dh)
    finally:
        kernels.utils_point = helpers
    cost, _, _, ground, ceiling, _ = tomo.point2map(points)
    np.savez(path, center=center, resolution=cfg.resolution, cost=cost.astype('f2'),
             ground=ground.astype('f2'), ceiling=ceiling.astype('f2'))
    return dict(**vars(cfg), initial_slices=layers, retained_slices=len(cost))


def floors(plan, min_area=10., half_band=.15):
    """Count each observed surface once per XY, even across repeated PCT slices."""
    valid = np.isfinite(plan.z) & (plan.cost <= plan.limit)
    if not valid.any():
        return []
    heights = np.where(valid, plan.z, np.inf)
    heights.sort(axis=0)
    distinct = np.isfinite(heights)
    distinct[1:] &= heights[1:] != heights[:-1]
    z = heights[distinct]
    dz = .025
    bins = np.arange(z.min() - 1., z.max() + 1., dz)
    hist, _ = np.histogram(z, bins)
    smooth = gaussian_filter1d(hist.astype(float), .05 / dz)
    peaks, _ = find_peaks(smooth, distance=.80 / dz, height=1.)
    result = []
    for peak in peaks:
        level = bins[peak] + dz / 2
        band = valid & (abs(plan.z - level) <= half_band)
        regions, count = label(band.any(axis=0))
        if not count:
            continue
        sizes = np.bincount(regions.ravel())[1:]
        area = float(sizes.max() * plan.r ** 2)
        if area < min_area:
            continue
        mask = regions == sizes.argmax() + 1
        # A reproducible query point in the interior, independent of A* success.
        dist = distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1]
        i, j = np.unravel_index(dist.argmax(), mask.shape)
        k = np.argmin(np.where(band[:, i, j], plan.cost[:, i, j], np.inf))
        xy = (np.array([i, j]) - plan.offset) * plan.r + plan.center
        target = [*xy.tolist(), float(plan.z[k, i, j])]
        zmap = np.min(np.where(band, plan.z, np.inf), axis=0)
        result.append(dict(z_m=float(np.median(zmap[mask])), area_m2=area,
                           target_m=target, mask=mask))
    return result


def screen_top(plan, candidates, points):
    """Keep an unobserved upper surface over a lower floor for review only."""
    if len(candidates) < 2:
        return candidates, []
    top = candidates[-1]
    mask = top['mask']
    if not any(np.any(mask & f['mask']) for f in candidates[:-1]):
        return candidates, []
    high = points[points[:, 2] >= top['z_m'] + plan.body.top, :2]
    ij = np.rint((high - plan.center) / plan.r).astype(int) + plan.offset
    if mask[tuple(ij.T)].any():
        return candidates, []
    return candidates[:-1], [dict(z_m=top['z_m'], area_m2=top['area_m2'],
                                  reason='no_upper_observation_over_stacked_surface')]


def query(plan, levels, out):
    nodes = [plan.select(f['target_m']) for f in levels]
    pairs = [(i, i+1) for i in range(len(nodes)-1)]
    if len(nodes) > 2:
        pairs.append((0, len(nodes)-1))
    results = {}
    for lo, hi in pairs:
        for i, j in ((lo, hi), (hi, lo)):
            key = f'{i+1}to{j+1}'
            if isinstance(nodes[i], str) or isinstance(nodes[j], str):
                results[key] = dict(status='invalid_endpoint')
                continue
            path, _ = plan.route(nodes[i], nodes[j])
            if path is None:
                results[key] = dict(status='no_valid_path')
                continue
            steps = np.diff(path, axis=0)
            max_dz = float(abs(steps[:, 2]).max())
            row = results[key] = dict(max_dz_m=max_dz)
            if max_dz > PCT['step_max']:
                row.update(status='excess_step')
                continue
            row.update(status='found', length_m=float(np.linalg.norm(steps, axis=1).sum()))
            np.savetxt(out / (key + '.csv'), path, delimiter=',', header='x,y,z', comments='')
    return results


def run(pcd, out, root):
    points = read_xyz(pcd)
    if not np.isfinite(points).all():
        raise ValueError('Non-finite XYZ')
    out.mkdir(parents=True, exist_ok=False)
    grid, lib = out / 'grid.npz', root / 'astar.so'
    params = build_grid(points, root, grid)
    plan = Pct(grid, lib, body=Body(), cloud=points)
    levels, review = screen_top(plan, floors(plan), points)
    np.savez_compressed(out / 'floors.npz', center=plan.center, resolution=plan.r,
                        **{f'f{i}': f.pop('mask') for i, f in enumerate(levels, 1)})
    queries = query(plan, levels, out)
    summary = dict(version=2, source=str(pcd), points=len(points), sha256=digest(pcd),
                   library_sha256=digest(lib), pct=params, body_m=asdict(plan.body),
                   floors=levels, review=review, queries=queries)
    (out / 'results.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    print(out, [round(f['z_m'], 3) for f in levels],
          [k for k, v in queries.items() if v['status'] == 'found'], flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--plot', action='store_true', help='Draw the automatic floor masks')
    args = parser.parse_args()
    run(args.pcd, args.out, args.root)
    if args.plot:
        from floor_sections import render
        render(args.out)
