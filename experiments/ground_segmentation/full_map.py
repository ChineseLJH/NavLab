"""Full-map ground candidates for Point-LIO building_full/v001."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import write_pcd
from navlab_mapping.saved import read_map, read_xyz
from methods import cloth, height_band, plane
from run import measure

MAP = Path('maps/building_full/v001')
MAP_HASH = '66144c707df6a81301d0071213dd1dcfb5191280b25fb0b0940eb990a2299b40'


VIEW = dict(voxel_m=[.12, .12, .02], window=5, min_support=13, below_sensor_m=.10)


def horizontal(xyz):
    """Count distinct XY cells with returns at approximately the query point's Z."""
    step = np.array(VIEW['voxel_m'])
    x, y, z = np.floor((xyz - xyz.min(axis=0)) / step).astype(np.int32).T
    occupied = np.zeros((z.max() + 1, y.max() + 1, x.max() + 1), np.uint8)
    occupied[z, y, x] = 1
    support = np.empty_like(occupied)
    for i in range(len(occupied)):
        layer = occupied[max(i - 1, 0):i + 2].max(axis=0)
        cv2.boxFilter(layer, -1, (VIEW['window'],)*2, dst=support[i], normalize=False,
                      borderType=cv2.BORDER_CONSTANT)
    return support[z, y, x] >= VIEW['min_support']


def sensor_heights(path, hashes, trajectory, count):
    with np.load(path) as source:
        ends = source['ends']
        if (source['map_sha256'] != hashes['map.pcd']
                or source['trajectory_sha256'] != hashes['frontend.tum']):
            raise ValueError('Frame index does not match the map and trajectory')
    if (ends.dtype.kind != 'i' or ends.shape != (len(trajectory),) or ends[-1] != count
            or np.any(ends < 0) or np.any(np.diff(ends) < 0)):
        raise ValueError('Invalid frame boundaries')
    return np.repeat(trajectory[:, 2], np.diff(ends, prepend=0))


def split(out, xyz, mask):
    # Preserve the original within-class order. Check the saved files, not just counts.
    for name, selected in [('ground', mask), ('remaining', ~mask)]:
        part = xyz[selected]
        if not len(part):
            raise ValueError(f'Empty {name} class')
        path = out / f'{name}.pcd'
        write_pcd(path, len(part), [part.tobytes()])
        if not np.array_equal(part, read_xyz(path)):
            raise ValueError(f'PCD round trip failed for {name}')


def score(path, hashes, masks, rows):
    with np.load(path) as data:
        if data['map_sha256'] != hashes['map.pcd']:
            raise ValueError('Wrong reference map')
        for name in data.files:
            if name == 'map_sha256':
                continue
            region = data[name]
            for method, mask in masks.items():
                if region.shape != mask.shape or region.dtype != bool:
                    raise ValueError('Wrong reference mask')
                rows[method]['hits'][name] = int((region & mask).sum())
        return {k: int(data[k].sum()) for k in data.files if k != 'map_sha256'}


def study(out, sources=None, reference=None, library=None):
    meta = check(MAP)
    if meta['sha256']['map.pcd'] != MAP_HASH:
        raise ValueError('Expected the 04 v001 map')
    xyz = read_map(MAP)
    out.mkdir(parents=True, exist_ok=False)
    methods = {'height': height_band(.67)}
    if library:
        import CSF
        methods.update(pcl=plane(library, .67), csf=lambda p: cloth(p, CSF))
    methods['horizontal'] = horizontal
    selected = 'horizontal'
    if sources:
        _, trajectory = read_tum(MAP / 'frontend.tum')
        sensor_z = sensor_heights(sources, meta['sha256'], trajectory, len(xyz))
        methods['view'] = lambda p: horizontal(p) & (p[:, 2] < sensor_z - VIEW["below_sensor_m"])
        selected = 'view'
    rows, masks = {}, {}
    for name, fn in methods.items():
        mask, ms = measure(fn, xyz)
        masks[name] = mask
        rows[name] = dict(ground=int(mask.sum()), ms=ms, hits={},
                          mask_sha256=hashlib.sha256(np.packbits(mask)).hexdigest())
    report = dict(map=meta['id'], files=meta['sha256'], points=len(xyz), selected=selected,
                  numpy=np.__version__, opencv=cv2.__version__, results=rows)
    if sources:
        report['sources_sha256'] = digest(sources)
        report.update(schema='navlab.ground.v1', method='view', frame='map', parameters=VIEW)
    if reference:
        report['reference_sha256'] = digest(reference)
        report['reference_points'] = score(reference, meta['sha256'], masks, rows)
    split(out, xyz, masks[selected])
    np.savez_compressed(out / 'masks.npz', **masks)
    (out / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--sources', type=Path, help='Per-frame end offsets for view filtering')
    parser.add_argument('--reference', type=Path, help='Optional post-segmentation scoring only')
    parser.add_argument('--library', type=Path, help='PCL adapter, enables PCL + CSF baselines')
    study(**vars(parser.parse_args()))
