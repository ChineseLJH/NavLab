"""Compare the archived PCT search with its zero-heuristic variant on 1to4."""
import argparse
import ctypes
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from compare_search import geometry
from tower import HEIGHT, MAP, PCT, load_route
from tower_plugins import Body, GRID_HASH, read_map
from routes import Pct

SOURCE_HASH = '432e704ed8a8da9e3c3768575c2d1aecd30eb2605408aaed9e6ab9a993c991cd'


def build(src, out, key):
    # Instrument the pinned source only in the isolated experiment output.
    source = src/'a_star/a_star_search.cc'
    if sha256(source.read_bytes()).hexdigest() != SOURCE_HASH:
        raise ValueError('Unexpected PCT source')
    text = source.read_text()
    if key == 'dijkstra':
        text = text.replace('tentative_g + GetHeuristic(neighbor_node, goal_node)', 'tentative_g')
    text = ('extern "C" { int pops = 0; double total_cost = 0.; }\n'+text
            .replace('open_set.push(start_node);', 'pops = 0; open_set.push(start_node);')
            .replace('open_set.pop();', 'open_set.pop(); ++pops;')
            .replace('while (current_node->parent != nullptr) {',
                     'total_cost = current_node->g; while (current_node->parent != nullptr) {'))
    output = out/(key+'.so')
    adapter = Path(__file__).resolve().parents[1]/'traversability/astar.cpp'
    subprocess.run(['g++', '-std=c++17', '-O2', '-DNDEBUG', '-I/usr/include/eigen3', '-I'+str(src),
                    '-shared', '-fPIC', '-x', 'c++', '-', str(adapter), '-o', str(output)],
                   input=text, text=True, check=True)
    return output


def run(root, out):
    raw = load_route()-[0., 0., HEIGHT]
    grid = PCT/'grid.npz'
    if sha256(grid.read_bytes()).hexdigest() != GRID_HASH:
        raise ValueError('Unexpected grid')
    out.mkdir(parents=True, exist_ok=False)
    src = root/'deps/pct/planner/lib/src'
    libs = {k: build(src, out, k) for k in ('astar', 'dijkstra')}
    model = Pct(grid, libs['astar'], body=Body(), cloud=read_map(Path('maps')/MAP))
    a, b = model.select(raw[0]), model.select(raw[-1])
    handles = {key: ctypes.CDLL(str(lib.resolve())) for key, lib in libs.items()}
    times = {key: [] for key in libs}
    results = dict(version=1, grid_sha256=GRID_HASH, source_sha256=SOURCE_HASH)
    for i in range(22):
        for key in list(libs)[::1 if i%2 else -1]:
            lib = handles[key]
            lib.search.argtypes = model.search.argtypes
            lib.search.restype = model.search.restype
            model.search = lib.search
            path, ms = model.route(a, b)
            if path is None or abs(np.diff(path[:, 2])).max() > .17:
                raise ValueError('Invalid PCT path')
            if key == 'astar' and not np.allclose(path, raw, rtol=0, atol=1e-7):
                raise ValueError('Could not reproduce the archived route')
            if i >= 2:
                times[key].append(ms)
            if i == 0:
                np.savetxt(out/(key+'.csv'), path, delimiter=',')
                results[key] = dict(**geometry(path), pops=ctypes.c_int.in_dll(lib, 'pops').value,
                                    cost=ctypes.c_double.in_dll(lib, 'total_cost').value)
    for key, samples in times.items():
        results[key].update(median_ms=float(np.median(samples)), p95_ms=float(np.percentile(samples, 95)))
    (out/'results.json').write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    run(args.root, args.out)
