"""Offline voxel fusion of timestamp-paired body scans. Never modifies input poses."""
import json
import shutil

import numpy as np

from .catalog import metadata, partial_run
from .offline import read_tum
from .recorder import transform, write_pcd
from .saved import read_xyz


def votes(scan, pose, voxel):
    """One vote per occupied cell per frame, even for a dense near-field scan."""
    xyz = transform(scan, pose)
    if not np.isfinite(xyz).all() or not (np.isfinite(voxel) and voxel > 0):
        raise ValueError('Expected finite points and positive voxel size')
    cells = np.floor(xyz / voxel).astype(np.int64) + (1 << 20)
    if np.any((cells < 0) | (cells >= 1 << 21)):
        raise ValueError('Out of voxel range')
    keys = (cells[:, 0] << 42) | (cells[:, 1] << 21) | cells[:, 2]
    unique, first = np.unique(keys, return_index=True)
    return unique, xyz[first].astype('f4')


def representatives(keys, points, frames):
    """Keep the observed sample closest to the inter-frame mean, never a synthetic point."""
    if not len(keys):
        raise ValueError('Empty archive')
    order = np.argsort(keys, kind='stable')
    starts = np.r_[0, np.flatnonzero(np.diff(keys[order])) + 1]
    counts = np.diff(np.r_[starts, len(keys)])
    selected = np.empty(len(counts), dtype=np.int64)
    for begin in range(0, len(starts), 25000):
        end = min(begin + 25000, len(starts))
        n = counts[begin:end]
        ids = order[starts[begin]:starts[begin] + n.sum()]
        pos = starts[begin:end] - starts[begin]
        xyz = points[ids].astype(float)
        mean = np.add.reduceat(xyz, pos, axis=0) / n[:, None]
        err = np.sum((xyz - np.repeat(mean, n, axis=0))**2, axis=1)
        best = err == np.repeat(np.minimum.reduceat(err, pos), n)
        pick = np.minimum.reduceat(np.where(best, np.arange(len(err)), len(err)), pos)
        selected[begin:end] = ids[pick]
    return points[selected], frames[selected], counts, order[starts]


def closer_support(xyz, frames, counts, poses):
    """Strongest local competitor observed at less than 2/3 of the range."""
    from scipy.spatial import cKDTree
    ranges = np.linalg.norm(xyz - poses[frames, :3], axis=1)
    tree = cKDTree(xyz)
    support = np.zeros_like(counts)
    for i in range(0, len(xyz), 25000):
        part = slice(i, i + 25000)
        _, idx = tree.query(xyz[part], k=32, distance_upper_bound=.12, workers=4)
        valid = idx < len(xyz)
        idx[~valid] = 0
        closer = valid & (ranges[idx] * 1.5 < ranges[part, None])
        support[part] = np.where(closer, counts[idx], 0).max(axis=1)
    return support


def isolated_points(xyz, counts, keep, center):
    """Rescue one observed sample per isolated PCT gap using only near20 survivors."""
    from scipy.spatial import cKDTree

    recovered = np.zeros(len(xyz), dtype=bool)
    candidates = np.flatnonzero(~keep)
    if not len(candidates) or not keep.any():
        return recovered

    # Match the original PCT kernel (half-precision XY, round ties away from zero).
    delta = xyz[:, :2].astype('f2') - np.asarray(center, dtype='f2')
    if not np.isfinite(delta).all():
        raise ValueError('XY exceeds PCT half-precision range')
    grid = (np.sign(delta) * np.floor(abs(delta.astype(float)) / .10 + .5)).astype(np.int64)
    # Lexicographic lookup keeps the vertical intervals of stacked floors separate.
    cells = np.rec.fromarrays([*grid.T, xyz[:, 2].astype(float)], names='x,y,z')
    ref = np.sort(cells[keep])

    def observed(dx, dy, tolerance):
        probe = cells[candidates]
        probe.x += dx
        probe.y += dy
        z = probe.z.copy()
        probe.z = z - tolerance
        left = ref.searchsorted(probe)
        probe.z = z + tolerance
        return ref.searchsorted(probe, side='right') > left

    candidates = candidates[~observed(0, 0, .15)]
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx or dy:
                candidates = candidates[observed(dx, dy, .025)]
            if not len(candidates):
                return recovered

    # Veto edges, height conflicts and truncated neighbourhoods. Never propagate
    # newly recovered points into another candidate's support.
    tree = cKDTree(xyz[keep])
    chosen = {}
    for i in candidates[np.argsort(-counts[candidates], kind='stable')]:
        key = tuple(grid[i])
        if any(abs(z - xyz[i, 2]) <= .15 for z in chosen.get(key, ())):
            continue
        distance, ids = tree.query(xyz[i], k=96, distance_upper_bound=.20)
        ids = ids[np.isfinite(distance)]
        if not 8 <= len(ids) < 96:
            continue
        x, y, dz = (tree.data[ids] - xyz[i]).T
        if abs(dz).max() > .025:
            continue
        if all(np.any((sx*x > .02) & (sy*y > .02)) for sx in (-1, 1) for sy in (-1, 1)):
            recovered[i] = True
            chosen.setdefault(key, []).append(float(xyz[i, 2]))
    return recovered


def frame_votes(source, stamps, poses, voxel):
    chunks = []
    for i, (stamp, pose) in enumerate(zip(stamps, poses, strict=True)):
        keys, xyz = votes(read_xyz(source / 'clouds' / f'{stamp}.pcd'), pose, voxel)
        chunks.append((keys, xyz, np.full(len(keys), i, dtype=np.int32)))
        if (i + 1) % 400 == 0:
            print(f'融合进度 · {i + 1}/{len(stamps)}', flush=True)
    return tuple(np.concatenate(part) for part in zip(*chunks))


def fuse(source, out, voxel, method):
    """Create a separate exportable stage, publishing its manifest last."""
    info = metadata(source)
    if method not in ('multiframe', 'near20', 'near20_keep'):
        raise ValueError('Unknown fusion method')
    if (info.get('archive_stride') != 1 or 'backend' in info
            or (info['status'] != 'complete' and not partial_run(info))
            or info.get('frames') != ['odom', 'base_link']):
        raise ValueError('需要逐帧归档的 odom → base_link 前端结果')
    trajectory = source / 'frontend.tum'
    stamps, _ = read_tum(trajectory)
    if len(stamps) != info['paired'] or info.get('received') != len(stamps):
        raise ValueError('轨迹长度与配对帧数不一致')
    # Match the recorder at voxel boundaries, before quaternion normalization.
    poses = np.loadtxt(trajectory, ndmin=2)[:, 1:]
    out.mkdir()
    xyz, frames, counts, _ = representatives(*frame_votes(source, stamps, poses, voxel))
    details = dict(method=method, version=1, occupied=len(xyz), frame_votes=int(counts.sum()))
    if method in ('near20', 'near20_keep'):
        support = closer_support(xyz, frames, counts, poses)
        keep = counts * 5 >= support
        details.update(percent=20, range_factor=1.5, radius_m=0.12, neighbors=32)
        if method == 'near20_keep' and keep.any():
            xy = xyz[keep, :2]
            center = (xy.min(axis=0) + xy.max(axis=0)) / 2
            restored = isolated_points(xyz, counts, keep, center)
            details.update(restored_points=int(restored.sum()), grid_center_m=center.tolist(),
                           grid_resolution_m=.10, height_tolerance_m=.025, empty_half_band_m=.15)
            keep |= restored
        xyz = xyz[keep]
    if not len(xyz):
        raise ValueError('融合结果为空')
    write_pcd(out / 'map.pcd', len(xyz), [xyz.astype('<f4', copy=False).tobytes()])
    shutil.copyfile(trajectory, out / 'frontend.tum')
    truth = source / 'ground_truth.tum'
    if truth.is_file():
        shutil.copyfile(truth, out / truth.name)
    stage = {k: info[k] for k in ('source', 'bag', 'frontend', 'extrinsic', 'frames', 'status',
                                  'expected', 'initializing', 'received', 'paired', 'poses') if k in info}
    stage.update(input_run=str(source), map_frame='odom', archive_stride=0, map_voxel=voxel,
                 fusion=details, points=len(xyz))
    (out / 'run.json').write_text(json.dumps(stage, ensure_ascii=False, indent=2) + '\n')
    print(f"融合完成 · {details['occupied']:,} 个体素，保留 {len(xyz):,} 点", flush=True)
