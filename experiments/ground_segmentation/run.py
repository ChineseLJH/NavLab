"""Compare candidate masks. Run from NavLab root with src/navlab_mapping on PYTHONPATH."""
import argparse
import csv
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import transform
from navlab_mapping.saved import read_map, read_xyz
from methods import cloth, height_band, patchwork, plane


def references(world, pose):
    """Partial geometry probes for BuildingFull 03 and 04, exclusively for scoring."""
    x, y, z = world.T
    labels = {}
    if abs(pose[2] - .70) < .02:
        labels['outdoor'] = (x < 0) & (abs(z) <= .03)
        labels['raised'] = (x < 0) & (z >= .12)
    interior = (x > 9.5) & (x < 19.9) & (abs(y) < 5.)
    for level, floor, sensor_z in [(2, 1.46, 2.16), (3, 2.983, 3.66), (4, 4.433, 5.14)]:
        if abs(pose[2] - sensor_z) < .02:
            labels[f'floor{level}'] = interior & (abs(z - floor) <= .03)
            labels['overhead'] = interior & (z > sensor_z + .25)
    # Insets of horizontal treads of the three flights in Building.dae.
    # Test only top surfaces below the sensor on the corresponding ascent.
    for name, cx, y0, dy, z0, count in [
            ('stairs12', 7.7, 5.20, -.873, .095, 10),
            ('stairs23', 21.8, -3.06, .873, 1.595, 11),
            ('stairs34', 21.8, -3.08, .873, 3.070, 10)]:
        if abs(pose[0] - cx) > 1 or not z0 + .5 < pose[2] < z0 + 2.1:
            continue
        i = np.rint((y - y0) / dy)
        labels[name] = ((abs(x - cx) < .80) & (i >= 0) & (i < count)
                        & (abs(y - y0 - dy * i) < .25) & (z < pose[2] - .1)
                        & (abs(z - z0 - .13636 * i) < .025))
    return labels


def measure(method, xyz):
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz) or xyz.dtype != np.float32
            or not xyz.flags.c_contiguous or not np.isfinite(xyz).all()):
        raise ValueError('Expected finite contiguous float32 XYZ')
    before = xyz.copy()
    start = perf_counter_ns()
    mask = method(xyz)
    ms = (perf_counter_ns() - start) / 1e6
    if mask.shape != (len(xyz),) or mask.dtype != bool or not np.array_equal(xyz, before):
        raise ValueError('Invalid mask or input modified')
    return mask, ms


def summarize(rows):
    results = {}
    for method in sorted({r['method'] for r in rows}):
        subset = [r for r in rows if r['method'] == method]
        times = [r['ms'] for r in subset]
        probes = {}
        for k in sorted({k[:-2] for r in subset for k in r if k.endswith('_n')}):
            n = sum(r.get(k + '_n', 0) for r in subset)
            hits = sum(r.get(k + '_hits', 0) for r in subset)
            probes[k] = dict(hits=hits, points=n, fraction=hits/n if n else None,
                             frames=sum(r.get(k + '_n', 0) > 0 for r in subset))
        results[method] = dict(p50_ms=float(np.median(times)), p95_ms=float(np.percentile(times, 95)),
                               empty_frames=sum(r['ground'] == 0 for r in subset), probes=probes)
    return results


def scans(folder, lib, out):
    run = json.loads((folder / 'run.json').read_text())
    if (run['frontend'], run['bag'], run['status'], run['frames'], run['archive_stride']) != (
            'pointlio', 'bags/building_full_03', 'complete', ['odom', 'base_link'], 10):
        raise ValueError('Expected 03 Point-LIO archive, stride 10')
    poses = dict(zip(*read_tum(folder / 'frontend.tum')))
    truth = dict(zip(*read_tum(folder / 'ground_truth.tum')))
    files = sorted((folder / 'clouds').glob('*.pcd'), key=lambda f: int(f.stem))
    stamps = [int(p.stem) for p in files]
    if len(stamps) != 275 or stamps != list(poses)[::10] or not set(stamps) <= truth.keys():
        raise ValueError('Incomplete archive or missing synchronized pose')
    methods = dict(height=height_band(.70), pcl=plane(lib, .70), patchwork=patchwork(.70))
    rows = []
    identity = hashlib.sha256()
    for stamp, path in zip(stamps, files):
        identity.update(f'{stamp} {digest(path)}\n'.encode())
        body = read_xyz(path)
        # Rotate into Point-LIO odom axes, keep the sensor at the origin.
        aligned = transform(body, [0., 0., 0., *poses[stamp][3:]])
        xyz = np.ascontiguousarray(aligned, dtype=np.float32)
        predictions = {name: measure(fn, xyz) for name, fn in methods.items()}
        labels = references(transform(body, truth[stamp]), truth[stamp])
        stairs = [region for key, region in labels.items() if key.startswith('stairs')]
        if stairs:
            treads = np.logical_or.reduce(stairs)
            labels['treads'] = treads
            labels['front'] = treads & (body[:, 0] > 0)
            labels['near_front'] = labels['front'] & (np.hypot(body[:, 0], body[:, 1]) <= 2.)
        for name, (mask, ms) in predictions.items():
            row = dict(stamp_ns=stamp, method=name, points=len(body), ground=int(mask.sum()), ms=ms,
                       mask_sha256=hashlib.sha256(np.packbits(mask)).hexdigest())
            for key, region in labels.items():
                row[key + '_n'] = int(region.sum())
                row[key + '_hits'] = int((mask & region).sum())
            rows.append(row)
    with (out / 'scans.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, lineterminator='\n', fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    return dict(archive=str(folder), frames=len(files), points=sum(r['points'] for r in rows
                if r['method'] == 'height'), scans_sha256=identity.hexdigest(),
                files={k: digest(folder / k) for k in ['run.json', 'frontend.tum', 'ground_truth.tum']},
                results=summarize(rows))


def outdoor(lib):
    import CSF  # Load native library before starting the timer.

    folder = Path('maps/building_full/v001')
    meta = check(folder)
    if meta['sha256']['map.pcd'] != '66144c707df6a81301d0071213dd1dcfb5191280b25fb0b0940eb990a2299b40':
        raise ValueError('Expected 04 v001 map')
    points = read_map(folder)
    xyz = points[points[:, 0] < 26.]
    results = {}
    for name, method in [('height', height_band(.67)), ('pcl', plane(lib, .67)), ('csf', lambda p: cloth(p, CSF))]:
        mask, ms = measure(method, xyz)
        if not results:
            baseline = mask
        results[name] = dict(ground=int(mask.sum()), added=int((mask & ~baseline).sum()),
                             removed=int((~mask & baseline).sum()), ms=ms,
                             mask_sha256=hashlib.sha256(np.packbits(mask)).hexdigest())
    return dict(map=meta['id'], files=meta['sha256'], points=len(xyz), results=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('library', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    result = dict(python=platform.python_version(), numpy=np.__version__,
                  packages={k: version(k) for k in ['pypatchworkpp', 'cloth-simulation-filter']},
                  scan03=scans(args.archive, args.library, args.out), outdoor04=outdoor(args.library))
    (args.out / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
