"""Plan and track one flat BuildingFull test route on a 10 cm grid."""
from heapq import heappop, heappush
import math
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from grid import FREE, GROUND, RES, ORIGIN, cells

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from body_geometry import Body

GOAL = np.array([16.05, -12.45])
RADIUS = Body().radius


def obstacles(points, shape):
    """Map-frame flat-ground slice. Require multiple returns per occupied cell."""
    z = points[:, 2] - GROUND
    x, y = cells(points[(z >= .15) & (z <= .92), :2]).T
    valid = (x >= 0) & (x < shape[1]) & (y >= 0) & (y < shape[0])
    keys, counts = np.unique(y[valid] * shape[1] + x[valid], return_counts=True)
    return keys[counts >= 3]


def search(valid, cost, ends, heuristic=True):
    """Eight neighbours. A zero heuristic gives a goal-directed-stop Dijkstra control."""
    # A blocked border avoids row wrap and bounds checks during expansion.
    weight = np.pad(np.where(valid, cost, np.inf), 1, constant_values=np.inf)
    stride = weight.shape[1]
    first, last = (int((y+1)*stride+x+1) for x, y in ends)
    w = weight.ravel().tolist()
    if heuristic:
        y, x = np.ogrid[:weight.shape[0], :stride]
        dx, dy = abs(x-last%stride), abs(y-last//stride)
        # The minimum cost multiplier is 1, even on a diagonal.
        h = (np.maximum(dx, dy)+(math.sqrt(2)-1)*np.minimum(dx, dy)).ravel().tolist()
    else:
        h = [0.] * len(w)
    best = [math.inf]*len(w)
    best[first] = 0.
    prev = [-1]*len(w)
    queue = [(h[first], 0., first)]
    moves = [(dy+dx, dy, dx, math.sqrt(2)/2 if dy and dx else .5)
             for dy in (-stride, 0, stride) for dx in (-1, 0, 1) if dy or dx]
    expanded = 0
    while queue:
        _, g, i = heappop(queue)
        if g != best[i]:
            continue
        expanded += 1
        if i == last:
            path = []
            while i != -1:
                path.append((i%stride-1, i//stride-1))
                i = prev[i]
            return np.array(path[::-1]), g, expanded
        for offset, dy, dx, scale in moves:
            j = i+offset
            alt = g+(w[i]+w[j])*scale
            if alt >= best[j]:
                continue
            if dx and dy and (w[i+dx] == math.inf or w[i+dy] == math.inf):
                continue
            best[j], prev[j] = alt, i
            heappush(queue, (alt+h[j], alt, j))
    return None, math.inf, expanded


def plan(grid, start, goal, planner='astar', stats=None):
    # Limit the graph to this outdoor test area, leaving room to detour.
    lo, hi = cells([[-3., -16.], [20., 4.]])
    ends = cells([start, goal]) - lo
    if np.any(ends < 0) or np.any(ends >= hi - lo):
        return None
    dist = distance_transform_edt(grid[lo[1]:hi[1], lo[0]:hi[0]] == FREE) * RES
    valid = dist >= .80
    if not valid[ends[:, 1], ends[:, 0]].all():
        return None
    cost = 1 + 3 * np.maximum(1.4 - dist, 0)**2
    if planner == 'scipy':
        path, total, count = scipy_search(valid, cost, ends)
    elif planner in ('astar', 'dijkstra'):
        path, total, count = search(valid, cost, ends, planner == 'astar')
    else:
        raise ValueError('Unknown planner')
    if stats is not None:
        stats.update(expanded=count, weighted_m=total*RES)
    return None if path is None else (path + lo + .5) * RES + ORIGIN


def scipy_search(valid, cost, ends):
    """Historical single-source SciPy Dijkstra for reproducible comparisons."""
    ids = np.arange(valid.size, dtype=np.int32).reshape(valid.shape)
    edges = []
    for dy, dx in [(0, 1), (1, 0), (1, 1), (1, -1)]:
        src = ids[:ids.shape[0]-dy, max(0, -dx):ids.shape[1]-max(dx, 0)]
        dst = src + dy * ids.shape[1] + dx
        keep = valid.flat[src] & valid.flat[dst]
        if dy and dx:
            keep &= valid.flat[src + dx] & valid.flat[dst - dx]
        a, b = src[keep], dst[keep]
        edges.append((a, b, (cost.flat[a] + cost.flat[b]) * .5 * math.hypot(dx, dy)))
    i, j, weights = map(np.concatenate, zip(*edges))
    graph = csr_matrix((weights, (i, j)), shape=(valid.size, valid.size))
    first, last = ids[ends[:, 1], ends[:, 0]]
    lengths, prev = dijkstra(graph, directed=False, indices=first, return_predecessors=True)
    if not np.isfinite(lengths[last]):
        return None, math.inf, None
    path = [last]
    while path[-1] != first:
        path.append(prev[path[-1]])
    y, x = np.unravel_index(path[::-1], valid.shape)
    return np.column_stack((x, y)), float(lengths[last]), None


def frozen_route(plans, index, grid, pos):
    """Replay a BuildingFull reference on a live route request, never by archive time."""
    from plugins import validate

    if len(plans) != 2 or index not in (0, 1):
        raise ValueError('Expected one initial route and one detour')
    route = np.asarray(plans[index]['xy'], dtype=float)
    if (route.ndim != 2 or route.shape[1] != 2 or len(route) < 2
            or not np.allclose(route[-1], GOAL, atol=1e-6, rtol=0)
            or np.linalg.norm(route-pos, axis=1).min() > .20):
        raise ValueError('Invalid frozen route or too far from current pose')
    validate(grid, route, route)
    return route


def track(route, pos, yaw):
    """Holonomic lookahead in map XY, rotated into the platform frame."""
    near = np.linalg.norm(route - pos, axis=1).argmin()
    ahead = route[near:]
    ds = np.linalg.norm(ahead - pos, axis=1)
    target = ahead[np.argmax(ds >= .85)] if np.any(ds >= .85) else route[-1]
    remaining = np.linalg.norm(route[-1] - pos)
    if remaining < .075:
        return (0., 0., 0.)
    dx, dy = target - pos
    bearing = math.atan2(dy, dx) - yaw
    error = math.atan2(math.sin(bearing), math.cos(bearing))
    speed = min(.65, remaining * .9) * max(.3, math.cos(error))
    return speed * math.cos(error), speed * math.sin(error), float(np.clip(1.6*error, -.65, .65))
