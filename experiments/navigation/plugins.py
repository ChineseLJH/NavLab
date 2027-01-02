"""Nav2 plugin adapter for the live BuildingFull experiment."""
from pathlib import Path
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

from avoidance import RADIUS
from grid import FREE, ORIGIN, RES, sample


def load_adapter():
    # With no extension on PYTHONPATH, the source directory is a namespace package.
    import nav2_trial
    if not hasattr(nav2_trial, 'Trial'):
        raise ImportError('Build the Nav2 adapter and set PYTHONPATH, or use experiments/navigation/closed_loop.sh')
    return nav2_trial


def inflate(grid):
    dist = distance_transform_edt(grid == FREE) * RES
    cost = 252 * np.exp(-3 * np.maximum(dist - RADIUS, 0))
    cost[dist > 1.4] = 0
    cost[dist <= RADIUS + 1e-8] = 253
    cost[grid != FREE] = 254
    return cost.astype(np.uint8)


def validate(grid, raw, route):
    if (len(route) < 2 or not np.isfinite(route).all() or
            not np.allclose(route[[0, -1]], raw[[0, -1]], rtol=0., atol=1e-6)):
        raise ValueError('Invalid smoothed path or changed endpoints')
    if np.any(route < ORIGIN) or np.any(route >= np.array(ORIGIN) + np.array(grid.shape[::-1]) * RES):
        raise ValueError('Smoothed path outside map')
    occupied = (np.argwhere(grid != FREE)[:, ::-1] + .5) * RES + ORIGIN
    gap = cKDTree(occupied).query(sample(route))[0].min()
    if gap < .72:
        raise ValueError(f'Smoothed path inside replan threshold: {gap}')
    return float(gap)


def limit(command):
    vx, vy, wz = command
    if not np.isfinite(command).all():
        raise ValueError('Non-finite velocity')
    scale = max(1., np.hypot(vx, vy)/.65)
    return float(vx/scale), float(vy/scale), float(np.clip(wz, -.65, .65))


class Plugins:
    def __init__(self, grid, mppi, smooth, params=None):
        nav2_trial = load_adapter()
        self.module = nav2_trial
        self.mppi = mppi
        self.smooth = smooth
        config = params or Path(__file__).with_name('nav2_trial') / 'params.yaml'
        self.log = dict(params=config.read_text(), plans=[])
        nav2_trial.init()
        self.adapter = nav2_trial.Trial(str(config), mppi, smooth, *grid.shape[::-1], RES, *ORIGIN, RADIUS)
        self.update(grid)

    def update(self, grid):
        self.grid = grid
        self.adapter.update(inflate(grid))

    def prepare(self, raw, stamp):
        delta = np.gradient(raw, axis=0)
        points = np.column_stack([raw, np.arctan2(delta[:, 1], delta[:, 0])])
        start = time.perf_counter_ns()
        route = np.asarray(self.adapter.prepare(points, stamp))
        entry = dict(raw=raw.tolist(), stamp=stamp, prepare_ns=time.perf_counter_ns()-start)
        self.log['plans'].append(entry)
        if self.smooth:
            entry['gap'] = validate(self.grid, raw, route)
        return route

    def command(self, pos, yaw, velocity, stamp):
        return limit(self.adapter.command((*pos, yaw), velocity, stamp))

    def close(self):
        del self.adapter
        self.module.shutdown()
