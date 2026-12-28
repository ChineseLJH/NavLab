"""Sparse multilevel terrain cells. No cell implies unknown, never clearance."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Settings:
    cell_m: float = .10
    split_m: float = .045
    max_span_m: float = .075
    fit_gap_m: float = .060
    neighbor_gap_m: float = .30
    min_support: int = 5
    flat_deg: float = 5.
    rough_m: float = .015
    step_m: float = .075
    max_step_m: float = .23
    min_patch_m2: float = .13
    min_run_m: float = .22
    max_run_m: float = 1.35
    rise_tolerance_m: float = .04
    min_width_m: float = .40
    max_gap_m: float = .50
    turn_deg: float = 35.
    run_ratio: float = .55
    vote_fraction: float = .25


def layers(points, labels, cfg):
    """Split each XY column at vertical gaps. A wall may have no usable layer."""
    if (points.ndim != 2 or points.shape[1] != 3 or not len(points)
            or not np.isfinite(points).all() or labels.shape != (len(points),)
            or labels.dtype != bool):
        raise ValueError('Expected finite Nx3 XYZ and one bool per row')
    ix, iy = np.floor(points[:, :2].astype(float) / cfg.cell_m).astype(np.int64).T
    order = np.lexsort((points[:, 2], iy, ix))
    ix, iy = ix[order], iy[order]
    x, y, z = points[order].astype(float).T
    boundary = (np.diff(ix) != 0) | (np.diff(iy) != 0) | (np.diff(z) > cfg.split_m)
    start = np.r_[0, np.flatnonzero(boundary) + 1]
    n = np.diff(np.r_[start, len(order)])
    span = z[start + n - 1] - z[start]
    data = dict(ix=ix[start], iy=iy[start], count=n, span_m=span)
    for key, a in [('x', x), ('y', y), ('z', z), ('ground_fraction', labels[order])]:
        data[key] = np.add.reduceat(a, start, dtype=float) / n
    return data


def neighbors(data, cfg):
    """Nearest elevation per adjacent XY column, with explicit column and gap checks."""
    ix, iy, z = (data[k] for k in ('ix', 'iy', 'z'))
    usable = np.flatnonzero(data['span_m'] <= cfg.max_span_m)
    if not len(usable):
        return
    stride = int(np.ptp(iy)) + 3
    col = (ix - ix.min()) * stride + (iy - iy.min())
    # Encode columns with empty margins so adjacent ranges cannot overlap.
    width = float(np.ptp(z)) + 2.
    key = col * width + (z - z.min())
    for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)]:
        delta = dx * stride + dy
        target = key[usable] + delta * width
        right = np.searchsorted(key[usable], target)
        a = usable[np.maximum(0, right - 1)]
        b = usable[np.minimum(len(usable) - 1, right)]
        j = np.where(abs(key[a] - target) < abs(key[b] - target), a, b)
        ok = (col[j] == col[usable] + delta) & (abs(z[j] - z[usable]) <= cfg.neighbor_gap_m)
        yield usable[ok], j[ok], dx * dy == 0


def features(points, labels, cfg=Settings()):
    """Least squares z = ax + by + c over nearby layer centroids, excluding ledges."""
    d = layers(points, labels, cfg)
    x, y, z = (d[k] for k in ('x', 'y', 'z'))
    n = len(z)
    support = (d['span_m'] <= cfg.max_span_m).astype(np.int16)
    sums = np.zeros((9, n))
    jump = np.full(n, np.nan)
    links = []
    for i, j, cardinal in neighbors(d, cfg):
        dz = abs(z[i] - z[j])
        if cardinal:
            jump[i] = np.fmax(jump[i], dz)
        same = dz <= cfg.fit_gap_m
        i, j = i[same], j[same]
        if cardinal:
            forward = i < j
            links.append((i[forward], j[forward]))
        support[i] += 1
        u, v, w = x[j]-x[i], y[j]-y[i], z[j]-z[i]
        for row, val in zip(sums, (u, v, w, u*u, v*v, w*w, u*v, u*w, v*w)):
            row[i] += val
    u, v, w, uu, vv, ww, uv, uw, vw = sums / np.maximum(1, support)
    uu -= u*u
    vv -= v*v
    ww -= w*w
    uv -= u*v
    uw -= u*w
    vw -= v*w
    det = uu*vv - uv*uv
    valid = (support >= cfg.min_support) & (det > 1e-3 * cfg.cell_m**4)
    det[~valid] = np.nan
    a, b = (uw*vv - vw*uv)/det, (vw*uu - uw*uv)/det
    d.update(support=support, jump_m=jump, slope_deg=np.degrees(np.arctan(np.hypot(a, b))),
             roughness_m=np.sqrt(np.maximum(0., ww - a*uw - b*vw)))
    return d, links


def patches(d, links, cfg):
    """Connected low-slope, low-residual components, independent of ground votes."""
    flat = (d['slope_deg'] <= cfg.flat_deg) & (d['roughness_m'] <= cfg.rough_m)
    root = np.arange(len(flat))
    if links:
        i, j = (np.concatenate(side) for side in zip(*links))
        ok = flat[i] & flat[j]
        i, j = i[ok], j[ok]
        while len(i):
            a, b = root[i], root[j]
            np.minimum.at(root, np.maximum(a, b), np.minimum(a, b))
            while np.any(root != root[root]):
                root = root[root]
            keep = root[i] != root[j]
            i, j = i[keep], j[keep]
    rows = np.flatnonzero(flat)
    rows = rows[np.argsort(root[rows])]
    groups = np.split(rows, np.flatnonzero(np.diff(root[rows])) + 1)
    components = []
    for idx in groups:
        if len(idx)*cfg.cell_m**2 < cfg.min_patch_m2:
            continue
        coords = np.column_stack([d[k][idx] for k in ('x','y','z')])
        center = np.median(coords, axis=0)
        if np.percentile(abs(coords[:, 2] - center[2]), 90) > cfg.rise_tolerance_m:
            continue
        components.append((idx, center))
    return sorted(components, key=lambda p: p[1][2])


def stairs(d, components, cfg):
    """Find chains of three or more rising, aligned tread candidates."""
    centers = np.array([c for _, c in components])
    votes = np.array([d['ground_fraction'][idx].mean() for idx, _ in components])
    xy = np.column_stack([d['x'], d['y']])
    edges = [[] for _ in components]
    for i, (rows, center) in enumerate(components):
        delta = centers - center
        run = np.linalg.norm(delta[:, :2], axis=1)
        rise = delta[:, 2]
        nearby = ((rise >= cfg.step_m) & (rise <= cfg.max_step_m)
                  & (run >= cfg.min_run_m) & (run <= cfg.max_run_m))
        for j in np.flatnonzero(nearby):
            direction = delta[j, :2] / run[j]
            across = np.array([-direction[1], direction[0]])
            a, b = xy[rows], xy[components[j][0]]
            lo, hi = np.quantile(a @ across, [.05, .95])
            left, right = np.quantile(b @ across, [.05, .95])
            if min(hi, right) - max(lo, left) < cfg.min_width_m:
                continue
            if np.min(b @ direction) - np.max(a @ direction) > cfg.max_gap_m:
                continue
            edges[i].append((int(j), direction, rise[j], run[j]))
    # The graph is ordered by elevation. Keep the longest consistent path per edge.
    best = {}
    for i in reversed(range(len(edges))):
        for j, axis, rise, run in edges[i]:
            path = [i, j]
            for k, vector, dz, dist in edges[j]:
                if (axis @ vector < np.cos(np.deg2rad(cfg.turn_deg))
                        or abs(rise - dz) > cfg.rise_tolerance_m
                        or min(run, dist) < cfg.run_ratio * max(run, dist)):
                    continue
                if sum(votes[t] >= cfg.vote_fraction for t in (i, j, k)) < 2:
                    continue
                option = [i] + best[j, k]
                if len(option) > len(path):
                    path = option
            best[i, j] = path
    ids = np.zeros(len(d['z']), dtype=np.int32)
    flights = []
    for path in sorted(best.values(), key=len, reverse=True):
        if len(path) < 3 or any(ids[components[k][0][0]] for k in path):
            continue
        diff = np.diff(centers[path], axis=0)
        flights.append(dict(id=len(flights)+1, centers_m=centers[path].tolist(),
                            ground_fractions=votes[path].tolist(), rises_m=diff[:, 2].tolist(),
                            spacings_m=np.linalg.norm(diff[:, :2], axis=1).tolist()))
        for k in path:
            ids[components[k][0]] = len(flights)
    d['stair_id'] = ids
    return flights


CLASSES = ('unknown', 'flat', 'slope', 'rough', 'edge', 'stairs')


def analyze(points, labels, cfg=Settings()):
    d, links = features(points, labels, cfg)
    flights = stairs(d, patches(d, links, cfg), cfg)
    # Descriptive geometry, not a traversal cost. Evidence of a step wins over flatness.
    kinds = np.zeros(len(d['z']), dtype=np.uint8)
    valid = np.isfinite(d['slope_deg'])
    support = valid & (d['ground_fraction'] >= cfg.vote_fraction)
    kinds[support] = CLASSES.index('flat')
    kinds[support & (d['slope_deg'] > cfg.flat_deg)] = CLASSES.index('slope')
    kinds[support & (d['roughness_m'] > cfg.rough_m)] = CLASSES.index('rough')
    kinds[valid & (d['jump_m'] >= cfg.step_m)] = CLASSES.index('edge')
    kinds[d['stair_id'] > 0] = CLASSES.index('stairs')
    d['kind'] = kinds
    return d, flights
