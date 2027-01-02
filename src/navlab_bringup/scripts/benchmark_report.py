"""Read a finished benchmark, validate its inputs and build a fresh evaluation."""
from datetime import datetime
import json
from pathlib import Path
import sys

import numpy as np

from navlab_evaluation.benchmark import Evaluator, ROUTES, publish
from navlab_mapping.i18n import tr
from navlab_mapping.offline import read_tum, rebuild, select
from navlab_mapping.saved import read_xyz


def read_json(path):
    return json.loads(path.read_text())


def stages(root, batch, stamps, name):
    """Yield stage, poses and an existing map if its input clouds match the reference."""
    job = root / 'results' / name

    def verify(folder):
        meta = read_json(folder / 'run.json')
        if (meta['status'] != 'complete' or meta['frontend'] != name or
                meta['map_voxel'] != 0.05 or meta['paired'] != len(stamps)):
            raise ValueError(tr('Unexpected result metadata in {0}').format(folder))
        if [int(t) for t in (folder / 'timestamps_ns.txt').read_text().split()] != stamps:
            raise ValueError(tr('Mismatched scan timestamps in {0}').format(folder))

    def poses(path):
        times, values = read_tum(path)
        if times != stamps:
            raise ValueError(tr('Mismatched trajectory in {0}').format(path))
        return values

    verify(job)
    if name in batch['before']:
        before = read_tum(root / batch['before'][name])
        yield 'front', select(before, stamps)[1], None
        yield 'back', poses(job / 'frontend.tum'), job / 'baseline.pcd'
    else:
        direct = job.with_name(name + '_direct')
        verify(direct)
        initial = poses(job / 'frontend.tum')
        if not np.array_equal(initial, poses(direct / 'frontend.tum')):
            raise ValueError(tr('Inconsistent initial poses for {0}').format(name))
        yield 'front', initial, job / 'baseline.pcd'
        yield 'back', poses(job / 'rtab.tum'), job / 'rtab.pcd'
        yield 'direct', poses(direct / 'hba.tum'), direct / 'map.pcd'
    yield 'final', poses(job / 'hba.tum'), job / 'map.pcd'


def native_info(root, batch, name):
    folder = root / 'raw' / name
    info = read_json(folder / 'native.json')
    data = (root / batch['inputs'][name]).parent
    if name == 'kiss_slam':
        stats = data / 'stats.json'
        if stats.exists():
            stats = read_json(stats)
            info.update(submaps=stats['submaps'], closures=len(stats['closures']))
        if (data / 'sources.json').exists():
            info['sources'] = read_json(data / 'sources.json')
    else:
        graph = data / 'graph.txt'
        if graph.is_file():
            for line in graph.read_text().splitlines():
                key, _, value = line.partition(':')
                if key in ('num_submaps', 'num_matching_cost_factors'):
                    info[key] = int(value)
    return info


def generate(root):
    batch = read_json(root / 'benchmark.json')
    if batch['status'] != 'complete':
        raise ValueError(tr('Report requires a complete benchmark'))
    if set(batch['inputs']) != set(ROUTES) or set(batch['before']) != {'glim', 'kiss_slam'}:
        raise ValueError(tr('Expected five benchmark routes and two native odometry tracks'))
    jobs = root / 'results'
    source = jobs / 'glim'
    stamps = read_tum(source / 'frontend.tum')[0]
    if len(stamps) != batch['selected']:
        raise ValueError(tr('Unexpected number of timestamps'))
    truth = select(read_tum(root / batch['truth']), stamps)[1]
    out = root / 'reports' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    print(tr('Evaluating {0}').format(out), flush=True)
    # Both native routes export raw scans. Use the GLIM export as the
    # common reference even when the frontend has cropped nearby points.
    (out / 'pcd').symlink_to('../../results/glim/pcd')
    rebuild(out, truth, 0.05, 'reference.pcd')
    evaluator = Evaluator(truth, read_xyz(out / 'reference.pcd'))
    rows = []
    details = {}
    for name in ROUTES:
        print(tr('Evaluating {0}').format(name), flush=True)
        same_clouds = all(
            (jobs / name / 'pcd' / f'{i}.pcd').read_bytes() ==
            (source / 'pcd' / f'{i}.pcd').read_bytes()
            for i in range(len(stamps))
        )
        if name in batch['before']:
            details[name] = native_info(root, batch, name)
        else:
            details[name] = read_json(jobs / name / 'run.json')
        details[name]['reprojected'] = not same_clouds
        for stage, poses, cloud in stages(root, batch, stamps, name):
            if cloud is None or not same_clouds:
                cloud = out / f'{name}_{stage}.pcd'
                rebuild(out, poses, 0.05, cloud.name)
            row = evaluator.score(name, stage, poses, read_xyz(cloud))
            row['file'] = str(cloud.relative_to(root))
            rows.append(row)
    publish(out, batch, stamps, rows, details, evaluator.images)
    print(out / 'index.html', flush=True)


if __name__ == '__main__':
    generate(Path(sys.argv[1]))
