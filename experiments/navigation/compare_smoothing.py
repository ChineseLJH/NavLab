"""Offline A* vs Constrained Smoother audit. Never load a motion controller."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from avoidance import GOAL, plan
from compare_search import geometry
from grid import BLOCKED, HEIGHT, WIDTH, cells, sample
from plugins import Plugins, load_adapter, validate
from tower import MAP, PCT, HEIGHT as MOUNT, load_route
from tower_plugins import Body, checked_smooth, load_grid, oriented, section_cost, sweep
from navlab_mapping.saved import read_map

BASE = Path('data/navigation/20270102_search')
PARAMS = Path(__file__).with_name('nav2_trial')/'params.yaml'


def metrics(path, raw):
    steps = np.diff(path[:, :2], axis=0)
    angles = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
    turns = abs(np.rad2deg(np.diff(angles)))
    return dict(**geometry(path), sharp=int(np.sum(turns >= 30)),
                max_shift_m=float(np.linalg.norm(path-raw, axis=1).max()))


def outdoor(out):
    src = BASE/'box1'
    settings = json.loads((src/'settings.json').read_text())
    if settings['planner'] != 'astar' or settings['smooth']:
        raise ValueError('Need the unsmoothed A* archive')
    _, rec = json.loads((src/'plans.json').read_text())
    data = (src/'ground.pgm').read_bytes().split(b'\n', 3)[-1]
    grid = np.frombuffer(data, np.uint8).reshape(HEIGHT, WIDTH)[::-1].copy()
    hits = np.loadtxt(src/'hits.csv', delimiter=',')
    x, y = cells(hits[hits[:, 0] <= rec['stamp'], 1:]).T
    grid[y, x] = BLOCKED
    raw = plan(grid, rec['xy'][0], GOAL)
    np.testing.assert_allclose(raw, rec['xy'], rtol=0, atol=1e-7)
    adapter = Plugins(grid, mppi=False, smooth=True)
    try:
        smooth = adapter.prepare(raw, rec['stamp'])
    finally:
        adapter.close()
    result = dict(source=str(src), stamp=rec['stamp'])
    for name, path in [('raw', raw), ('smooth', smooth)]:
        result[name] = dict(**metrics(path, raw), gap_m=validate(grid, raw, path))
        np.savetxt(out/('outdoor_'+name+'.csv'), path, delimiter=',')
    return result


def tower(out):
    nav2_trial = load_adapter()

    src = BASE/'tower2'
    meta = json.loads((src/'plugins.json').read_text())
    raw = load_route()-[0., 0., MOUNT]
    smooth, checked = raw.copy(), raw.copy()
    body = Body()
    folder = Path('maps')/MAP
    if (sha256((folder/'map.pcd').read_bytes()).hexdigest() !=
            json.loads((PCT/'results.json').read_text())['sha256']
            or PARAMS.read_text() != meta['params']):
        raise ValueError('Map or plugin settings differ from tower2')
    p = load_grid(PCT/'grid.npz', read_map(folder), body)
    result = dict(source=str(PCT), sections=[])
    nav2_trial.init()
    adapter = nav2_trial.Trial(str(PARAMS), False, True, *p.z.shape[1:], p.r, *p.origin, body.radius)
    try:
        for item in meta['sections']:
            a, b = item['first'], item['last']
            part = raw[a:b+1]
            costs = section_cost(p, raw[max(a-25, 0):b+36])
            adapter.update(costs)
            xy = np.asarray(adapter.prepare(oriented(part[:, :2]), 0))
            path, blend, _ = checked_smooth(part, xy, p, costs, p.tree, body)
            smooth[a:b+1, :2] = xy
            checked[a:b+1] = path
            i, j = np.floor((sample(xy)-p.origin)/p.r).astype(int).T
            if np.any(i < 0) or np.any(j < 0) or np.any(i >= costs.shape[1]) or np.any(j >= costs.shape[0]):
                raise ValueError('Smoother left the map')
            bad = costs[j, i] >= 253
            centers = p.origin+(np.unique(np.column_stack((i[bad], j[bad])), axis=0)+.5)*p.r
            result['sections'].append(dict(first=a, last=b, blend=blend,
                                           full_grid_ok=not bad.any(), blocked_xy_m=centers.tolist()))
    finally:
        del adapter
        nav2_trial.shutdown()
    archived = np.loadtxt(src/'reference.csv', delimiter=',')-[0., 0., MOUNT]
    np.testing.assert_allclose(checked, archived, rtol=0, atol=1e-6)
    for name, path in [('raw', raw), ('smooth', smooth), ('checked', checked)]:
        gaps = sweep(path, p.tree, body)
        result[name] = dict(**metrics(path, raw), gap_m=float(gaps.min()),
                            below_threshold=np.flatnonzero(gaps <= body.reach).tolist())
        np.savetxt(out/('tower_'+name+'.csv'), path, delimiter=',')
    return result


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    result = dict(version=1, config_sha256=sha256(PARAMS.read_bytes()).hexdigest(),
                  outdoor=outdoor(out), tower=tower(out))
    (out/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    run(parser.parse_args().out)
