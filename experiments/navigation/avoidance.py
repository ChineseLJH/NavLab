"""Plan and track one flat BuildingFull test route on a 10 cm grid."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from grid import FREE, GROUND, RES, ORIGIN, cells

GOAL = np.array([16.05, -12.45])
RADIUS = .30


def obstacles(points, shape):
    """Map-frame flat-ground slice. Require multiple returns per occupied cell."""
    z = points[:, 2] - GROUND
    x, y = cells(points[(z >= .15) & (z <= .92), :2]).T
    valid = (x >= 0) & (x < shape[1]) & (y >= 0) & (y < shape[0])
    keys, counts = np.unique(y[valid] * shape[1] + x[valid], return_counts=True)
    return keys[counts >= 3]


def plan(grid, start, goal):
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
    ids = np.arange(dist.size, dtype=np.int32).reshape(dist.shape)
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
    graph = csr_matrix((weights, (i, j)), shape=(dist.size, dist.size))
    first, last = ids[ends[:, 1], ends[:, 0]]
    lengths, prev = dijkstra(graph, directed=False, indices=first, return_predecessors=True)
    if not np.isfinite(lengths[last]):
        return None
    path = [last]
    while path[-1] != first:
        path.append(prev[path[-1]])
    y, x = np.unravel_index(path[::-1], dist.shape)
    return (np.column_stack((x, y)) + lo + .5) * RES + ORIGIN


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
