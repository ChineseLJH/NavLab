"""Compare observed height bands in two manually selected map sections."""
import hashlib
import json
from pathlib import Path

import numpy as np

from full_map import MAP, MAP_HASH, check, read_map


def bands(y, z, low, high):
    hist, edges = np.histogram(z, np.arange(low, high + .02, .02))
    levels = []
    for i in range(1, len(hist) - 1):
        if hist[i] < 30 or hist[i] <= hist[i-1] or hist[i] < hist[i+1]:
            continue
        keep = abs(z - (edges[i] + .01)) < .025
        start, end = np.quantile(y[keep], [.05, .95])
        if end - start >= .20:
            levels.append(dict(points=int(keep.sum()), z_m=float(np.median(z[keep])),
                               y_start_m=float(start), y_end_m=float(end)))
    return levels


def profile():
    files = check(MAP)['sha256']
    if files['map.pcd'] != MAP_HASH:
        raise ValueError('Expected Point-LIO 04 v001')
    x, y, z = read_map(MAP).T
    masks = {'all': np.ones(len(x), dtype=bool)}
    reports = Path(__file__).resolve().parents[2] / 'docs/reports/ground_segmentation'
    for key, local, ref in [('pcl', 'replay04', 'replay_04'), ('view', 'full-map', 'full_map')]:
        info = json.loads((reports / ref / 'summary.json').read_text())
        path = Path('data/perception/20261228-ground') / local / 'masks.npz'
        with np.load(path) as data:
            mask = data[key]
        if (info['files'] != files or mask.shape != x.shape or mask.dtype != bool
                or hashlib.sha256(np.packbits(mask)).hexdigest() != info['results'][key]['mask_sha256']):
            raise ValueError('Mask does not match archived results')
        masks['without_' + key] = ~mask
    results = {}
    for name, cx, a, b, low, high in [('stairs23', 47.65, -9.7, -5.15, .90, 1.57),
                                     ('outdoor', 0., -5., 0., -.90, -.45)]:
        box = (abs(x-cx) < .60) & (y > a) & (y < b) & (z > low) & (z < high)
        results[name] = {}
        for method, mask in masks.items():
            keep = box & mask
            levels = bands(y[keep], z[keep], low, high)
            dz = np.diff([r['z_m'] for r in levels])
            dy = np.diff([r['y_start_m'] for r in levels])
            results[name][method] = dict(points=int(keep.sum()), levels=levels,
                                         rise_m=dz.tolist(), start_spacing_m=dy.tolist())
    return dict(files=files, results=results)


if __name__ == '__main__':
    print(json.dumps(profile(), indent=2))
