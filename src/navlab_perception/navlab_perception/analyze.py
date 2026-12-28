"""Run the offline terrain module on a versioned map and matching ground archive."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .ground import load_ground
from .terrain import analyze, CLASSES, Settings


def run(folder, ground, out, method='view'):
    if out.exists():
        raise FileExistsError(out)
    xyz, labels, source = load_ground(folder, ground, method)
    cfg = Settings()
    start = perf_counter()
    data, flights = analyze(xyz, labels, cfg)
    elapsed = perf_counter() - start
    if int(data['count'].sum()) != len(xyz):
        raise ValueError('Incomplete column aggregation')
    report = dict(schema='navlab.terrain.v1', frame='map', source=source,
                  settings=asdict(cfg), numpy=np.__version__, compute_s=elapsed,
                  layers=len(data['z']), kinds=list(CLASSES),
                  counts={k: int((data['kind'] == i).sum()) for i, k in enumerate(CLASSES)},
                  flights=flights)
    out.mkdir(parents=True, exist_ok=False)
    with (out / 'terrain.npz').open('xb') as stream:
        np.savez_compressed(stream, **data)
    with (out / 'summary.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Versioned NavLab map directory')
    parser.add_argument('ground', type=Path, help='Matching ground benchmark directory')
    parser.add_argument('out', type=Path, help='New output directory')
    parser.add_argument('--method', choices=['view', 'pcl'], default='view')
    report = run(**vars(parser.parse_args()))
    print(report['counts'], 'stair candidates:', len(report['flights']))
