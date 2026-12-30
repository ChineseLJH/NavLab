"""Hard body clearance on a PCT grid and along its returned 3-D polyline."""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class Body:
    radius: float = .30
    margin: float = .20
    bottom: float = .17
    top: float = .70

    def __post_init__(self):
        if not (np.isfinite([self.radius, self.margin, self.bottom, self.top]).all()
                and self.radius > 0 and self.margin >= 0 and 0 <= self.bottom < self.top):
            raise ValueError('Invalid body dimensions in metres')

    @property
    def reach(self):
        return self.radius + self.margin


def node_mask(plan, cloud, body):
    """Conservative z bands. Never project a wall through all floors."""
    if cloud.ndim != 2 or cloud.shape[1] != 3 or not len(cloud) or not np.isfinite(cloud).all():
        raise ValueError('Need a finite aligned XYZ cloud')
    # Include the area of unknown squares and the space between 8-connected nodes.
    protect = np.hypot(body.reach + plan.r / np.sqrt(2), plan.r / np.sqrt(2))
    blocked = np.stack([
        distance_transform_edt(np.pad(np.isfinite(z), 1))[1:-1, 1:-1] * plan.r <= protect
        for z in plan.z])
    blocked |= ~np.isfinite(plan.cost)
    # Include gateways, which the upstream solver may visit above its cost limit.
    ids = np.argwhere(~blocked & ((plan.cost <= plan.limit) | (plan.gates != 0)))
    if not len(ids):
        return blocked
    z = plan.z[tuple(ids.T)]
    order = z.argsort()
    ids, z = ids[order], z[order]
    cloud = cloud[cloud[:, 2].argsort()]
    # Group similar ground heights, expanding the body vertically by at most 1 cm.
    for group in np.split(np.arange(len(z)), np.flatnonzero(np.diff(np.floor(100*z))) + 1):
        lo = cloud[:, 2].searchsorted(z[group[0]] + body.bottom)
        hi = cloud[:, 2].searchsorted(z[group[-1]] + body.top, side='right')
        xy = (ids[group, 1:] - plan.offset) * plan.r + plan.center
        points = cloud[lo:hi, :2]
        if not len(points):
            continue
        near = ((points >= xy.min(0)-body.reach) & (points <= xy.max(0)+body.reach)).all(1)
        dist = cKDTree(points[near]).query(xy, distance_upper_bound=body.reach+1e-9)[0]
        blocked[tuple(ids[group[dist <= body.reach]].T)] = True
    return blocked


def sweep(path, tree, body, horizon=1.0):
    """Exact horizontal distance to returns in the swept vertical interval per edge.

    Returns infinity if no return lies within the search horizon, which must
    cover the hard radius. The edge parameter is clipped first by height.
    """
    if (not np.isfinite(horizon) or horizon < body.reach or len(path) < 2
            or not np.isfinite(path).all()):
        raise ValueError('Invalid path or search horizon')
    v = np.diff(path, axis=0)
    mid = path[:-1] + v/2 + [0, 0, (body.top + body.bottom)/2]
    bound = np.hypot(horizon, (body.top-body.bottom)/2) + np.linalg.norm(v, axis=1)/2
    result = np.full(len(v), np.inf)
    for i, (a, d) in enumerate(zip(path, v)):
        p = tree.data[tree.query_ball_point(mid[i], bound[i]+1e-9)] - a
        if d[2] == 0:
            p = p[(p[:, 2] >= body.bottom) & (p[:, 2] <= body.top)]
            lo, hi = 0., 1.
        else:
            first = (p[:, 2]-body.top)/d[2]
            last = (p[:, 2]-body.bottom)/d[2]
            lo = np.maximum(0., np.minimum(first, last))
            hi = np.minimum(1., np.maximum(first, last))
            ok = lo <= hi
            p, lo, hi = p[ok], lo[ok], hi[ok]
        if not len(p):
            continue
        length2 = d[:2] @ d[:2]
        t = np.clip(p[:, :2] @ d[:2] / length2, lo, hi) if length2 else np.zeros(len(p))
        dist = np.linalg.norm(p[:, :2] - t[:, None]*d[:2], axis=1).min()
        if dist <= horizon:
            result[i] = dist
    return result
