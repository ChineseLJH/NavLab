"""Replay a rigid front-mounted LiDAR and torso against the Building mesh."""
import argparse
from collections import deque
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scan_body import read_xyz
from stair_body import EPS, MODEL, cross2, digest, disk_extrema, dot, mesh
from body_geometry import FrontBody

RUNS = {'survey': '20270101_163802_266092', 'loops': '20270101_171014_934632'}
BODY = FrontBody()
CORNERS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])


def rectangle_extrema(tri, half):
    """Z range of each triangle inside the closed XY rectangle, including vertical faces."""
    a = tri[:, :, :2]
    d = np.roll(tri, -1, axis=1) - tri
    v = d[:, :, :2]
    parallel = abs(v) < 1e-14
    div = np.where(parallel, 1., v)
    t0, t1 = (-half-a)/div, (half-a)/div
    l = np.maximum(0., np.where(parallel, -np.inf, np.minimum(t0, t1)).max(2))
    r = np.minimum(1., np.where(parallel, np.inf, np.maximum(t0, t1)).min(2))
    valid = (l <= r+EPS) & ~np.any(parallel & (abs(a) > half+EPS), axis=2)
    left, right = tri[:, :, 2]+l*d[:, :, 2], tri[:, :, 2]+r*d[:, :, 2]
    lo = np.where(valid, np.minimum(left, right), np.inf).min(1)
    hi = np.where(valid, np.maximum(left, right), -np.inf).max(1)
    # The remaining possible vertices are rectangle corners inside a triangle.
    n = np.cross(d[:, 0], d[:, 1])
    nz = n[:, 2]
    for xy in CORNERS*half:
        inside = (abs(nz) > 1e-14) & (cross2(v, xy-a)*np.sign(nz[:, None]) >= -1e-12).all(1)
        z = tri[:, 0, 2] - dot(n[:, :2], xy-a[:, 0])/np.where(inside, nz, 1.)
        lo = np.where(inside, np.minimum(lo, z), lo)
        hi = np.where(inside, np.maximum(hi, z), hi)
    return lo, hi


def middle_distance(tri, half, crosses):
    """Euclidean XY distance from the z=0 triangle section to the rectangle."""
    a = tri[:, [0, 1, 2]]
    b = tri[:, [1, 2, 0]]
    dz = b[:, :, 2]-a[:, :, 2]
    t = -a[:, :, 2]/np.where(dz != 0., dz, 1.)
    valid = ((dz != 0.) | (a[:, :, 2] == 0.)) & (t >= 0.) & (t <= 1.)
    points = a[:, :, :2]+(b[:, :, :2]-a[:, :, :2])*np.where(valid, t, 0.)[:, :, None]
    # Include both ends of a coplanar edge, including a triangle entirely in z=0.
    gap = np.linalg.norm(np.maximum(abs(points)-half, 0.), axis=2)
    best = np.where(valid, gap, np.inf).min(1)
    end = np.roll(points, -1, axis=1)
    both = valid & np.roll(valid, -1, axis=1)
    v = end-points
    for corner in CORNERS*half:
        u = np.clip(dot(corner-points, v)/np.maximum(dot(v, v), 1e-30), 0., 1.)
        gap = np.linalg.norm(points+u[:, :, None]*v-corner, axis=2)
        best = np.minimum(best, np.where(both, gap, np.inf).min(1))
    return np.where(crosses, 0., best)


def measure(tri, ids, values, center, half, radius=0.):
    p = tri - center
    xy = half[:2]
    use = ((p.min(1)[:, :2] <= xy+radius+EPS) & (p.max(1)[:, :2] >= -xy-radius-EPS)).all(1)
    q = p[use]
    lo, hi = disk_extrema(q, radius) if radius else rectangle_extrema(q, xy)
    np.minimum.at(values[:, 0], ids[use], np.where(hi < 0., -half[2]-hi, np.inf))
    np.minimum.at(values[:, 1], ids[use], np.where(lo > 0., lo-half[2], np.inf))
    mid = (p[:, :, 2].min(1) <= 0.) & (p[:, :, 2].max(1) >= 0.)
    if mid.any():
        section = p[mid]
        low, high = rectangle_extrema(section, xy)
        gap = middle_distance(section, xy, (low <= 0.) & (high >= 0.)) - radius
        np.minimum.at(values[:, 2], ids[mid], gap)


def geometry(tri, poses, body=BODY, padding=0.):
    """Transform neighbouring triangles to each optical frame. No pose flattening."""
    plane = np.array([[-64., -64., 0.], [64., -64., 0.], [64., 64., 0.], [-64., 64., 0.]])
    tri = np.concatenate((tri, plane[[[0, 1, 2], [2, 3, 0]]]))
    lo, hi = tri.min(1), tri.max(1)
    xyz = poses[:, 1:4]
    rot = Rotation.from_quat(poses[:, 4:]).as_matrix()
    values = np.full((len(poses), 6), np.inf)
    possible = np.zeros(len(poses), dtype=bool)
    shell = [0., 0., (body.housing_bottom+body.housing_top)/2]
    shell_half = np.array([0., 0., (body.housing_top-body.housing_bottom)/2])
    for i in range(0, len(xyz), 96):
        block = xyz[i:i+96]
        mask = ((lo <= block.max(0)+1.3) & (hi >= block.min(0)-1.3)).all(1)
        idx, face = np.where(((lo[mask] <= block[:, None]+1.3) & (hi[mask] >= block[:, None]-1.3)).all(2))
        idx += i
        p = (tri[mask][face]-xyz[idx, None]) @ rot[idx]
        if padding:
            # Enclose the housing with a box for the conservative interval test.
            for centre, half in ((body.center, np.array(body.half)),
                                 (shell, shell_half + [body.housing_radius, body.housing_radius, 0.])):
                size = half+padding
                q = p-centre
                use = ((q.min(1) <= size+EPS) & (q.max(1) >= -size-EPS)).all(1)
                low, high = rectangle_extrema(q[use], size[:2])
                possible[idx[use][(low <= size[2]+EPS) & (high >= -size[2]-EPS)]] = True
            continue
        measure(p, idx, values[:, :3], body.center, np.array(body.half))
        measure(p, idx, values[:, 3:], shell, shell_half, body.housing_radius)
    # Every feature within 0.50 m of either object lies in the search cube.
    values[values > .50] = np.inf
    return possible if padding else values


def summary(poses, values):
    report = {}
    for name, array in [('torso', values[:, :3]), ('housing', values[:, 3:])]:
        row = {}
        for key, col in zip(('bottom', 'top', 'middle'), array.T):
            k = int(np.argmin(col))
            row[key] = dict(gap_m=float(col[k]), stamp_s=float(poses[k, 0])) if np.isfinite(col[k]) else None
        hit = np.flatnonzero(array.min(1) <= EPS)
        row['hit_frames'] = len(hit)
        row['intervals_s'] = [[float(poses[g[0], 0]), float(poses[g[-1], 0])]
                              for g in np.split(hit, np.flatnonzero(np.diff(hit) > 1)+1) if len(g)]
        report[name] = row
    return report


def archive(key):
    return Path('data/mapping')/f'building_full_north_{key}_inverted_h50cm_ascent_noisy'/RUNS[key]/'frontend'


def scan_gaps(frames, body=BODY):
    """Maximum observed height below the mid-plane in the current oriented footprint."""
    origin, rot, _, _ = frames[-1]
    history = []
    for pos, basis, points, forward in reversed(frames):
        # Both scans are in the original carrier axes. Transform via relative odometry.
        local = points @ (basis.T @ rot) + (pos-origin) @ rot
        use = ((abs(local[:, 0]-body.center[0]) <= body.half[0])
               & (abs(local[:, 1]) <= body.half[1])
               & (local[:, 2] >= -.70) & (local[:, 2] <= body.center[2]))
        z = local[use, 2]
        visible = forward[use]
        history.append([z.max(initial=-np.inf), z[visible].max(initial=-np.inf)])
    peaks = np.maximum.accumulate(history, axis=0)
    levels = peaks[np.minimum([0, 4, 9], len(peaks)-1)]
    return np.where(np.isfinite(levels), body.bottom-body.lidar_height-levels, np.nan).ravel()


def replay(folder, poses):
    frames = deque(maxlen=10)
    checksum = sha256()
    rows = []
    for pose in poses:
        path = folder/'clouds'/f'{round(pose[0]*1e9)}.pcd'
        checksum.update(bytes.fromhex(digest(path)))
        cloud = read_xyz(path)
        if not np.isfinite(cloud).all():
            raise ValueError('Invalid archived scan')
        # Keep a large neighbourhood. Check the 10-frame translation before trusting it.
        keep = (abs(cloud[:, 0]) <= 2.5) & (abs(cloud[:, 1]) <= 2.5) & (abs(cloud[:, 2]) <= 2.5)
        p = np.asarray(cloud[keep], dtype=float)
        frames.append((pose[1:4], Rotation.from_quat(pose[4:]).as_matrix(), p, p[:, 0] > 0.))
        if any(np.linalg.norm(pos-pose[1:4]) > 1.5 for pos, *_ in frames):
            raise ValueError('Excessive motion between scans')
        rows.append(scan_gaps(frames))
    return np.array(rows), checksum.hexdigest()


def swept_check(tri, poses):
    """Bound all material points along translation + shortest-path rotation."""
    a, b = poses[:-1], poses[1:]
    # A point at distance r from the optical origin moves by at most r*angle.
    radius = np.linalg.norm(abs(np.array(BODY.center))+BODY.half)
    if radius < np.hypot(BODY.housing_radius, BODY.housing_top):
        raise ValueError('Housing outside rotation bound')
    bounds = []
    for depth in range(7):
        ra, rb = Rotation.from_quat(a[:, 4:]), Rotation.from_quat(b[:, 4:])
        delta = (ra.inv()*rb).as_rotvec()
        mid = (a+b)/2
        mid[:, 4:] = (ra*Rotation.from_rotvec(delta/2)).as_quat()
        bound = .5*(np.linalg.norm(a[:, 1:4]-b[:, 1:4], axis=1)
                    + radius*np.linalg.norm(delta, axis=1)).max()
        if bound > .10:
            raise ValueError('Discontinuous pose stream')
        possible = geometry(tri, mid, padding=float(bound)+EPS)
        bounds.append(dict(checked=len(a), padding_m=float(bound)+EPS, uncertain=int(possible.sum())))
        if not possible.any() or depth == 6:
            break
        left, right, m = a[possible], b[possible], mid[possible]
        a, b = np.vstack([left, m]), np.vstack([m, right])
    return bounds


def load_poses(path, period):
    p = np.loadtxt(path, ndmin=2)
    if (len(p) < 2 or p.shape[1] != 8 or not np.isfinite(p).all()
            or not np.allclose(np.diff(p[:, 0]), period)
            or not np.allclose(np.linalg.norm(p[:, 4:], axis=1), 1.)):
        raise ValueError(f'Invalid poses: {path}')
    return p


def from_center(poses, body=BODY):
    """Preserve the original nominal support track, then recover front optical poses."""
    front = poses.copy()
    front[:, 3] += body.center[2]
    front[:, 1:4] -= Rotation.from_quat(poses[:, 4:]).apply(body.center)
    return front


def run(scene, out, center_track=False):
    report = dict(version=4, profile='front_box_v1', dimensions_m=asdict(BODY), model_sha256=MODEL)
    report['preserved_track'] = 'nominal_support' if center_track else 'optical'
    tri = mesh(scene)
    out.mkdir(parents=True, exist_ok=False)
    for key in RUNS:
        folder = archive(key)
        meta = json.loads((folder/'run.json').read_text())
        if (meta['status'] != 'complete' or meta['frames'] != ['odom', 'base_link']
                or Path(meta['bag']).name != folder.parents[1].name
                or meta['frontend'] != 'pointlio' or meta['archive_stride'] != 1):
            raise ValueError('Unexpected north ascent')
        truth = load_poses(folder/'ground_truth.tum', .02)
        if center_track:
            truth = from_center(truth)
        values = geometry(tri, truth)
        centers = truth[:, 1:4]+Rotation.from_quat(truth[:, 4:]).apply(BODY.center)
        np.savetxt(out/(key+'.csv'), np.column_stack([truth[:, 0], centers, values]), fmt='%.10g',
                   delimiter=',', comments='', header='time,x,y,z,bottom,top,middle,shell_bottom,shell_top,shell_middle')
        hashes = {f: digest(folder/f) for f in ('run.json', 'ground_truth.tum', 'frontend.tum')}
        row = report[key] = dict(folder=str(folder), inputs_sha256=hashes, poses=len(truth),
                                 **summary(truth, values), sweep=swept_check(tri, truth))
        print(key, row, flush=True)
        if key == 'survey' and not center_track:
            poses = load_poses(folder/'frontend.tum', .10)
            ids = np.searchsorted(truth[:, 0], poses[:, 0])
            if (len(poses) != meta['paired'] or ids[-1] >= len(truth)
                    or not np.array_equal(truth[ids, 0], poses[:, 0])):
                raise ValueError('Missing same-stamp frames')
            gaps, checksum = replay(folder, poses)
            reference = values[ids, 0]
            labels = ['raw1', 'front1', 'raw5', 'front5', 'raw10', 'front10']
            np.savetxt(out/'observations.csv', np.column_stack([poses[:, 0], reference, gaps]),
                       fmt='%.10g', delimiter=',', comments='', header=','.join(['time', 'mesh', *labels]))
            stats = row['observations'] = dict(clouds_digest_sha256=checksum, scans=len(poses))
            for label, col in zip(labels, gaps.T):
                valid = np.isfinite(col) & np.isfinite(reference)
                diff = col[valid]-reference[valid]
                stats[label] = dict(paired=int(valid.sum()), apparent_hits=int((col <= EPS).sum()),
                                    p95_abs_m=float(np.percentile(abs(diff), 95)) if len(diff) else None,
                                    max_overestimate_m=float(diff.max()) if len(diff) else None)
            print(stats, flush=True)
    (out/'results.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--scene', type=Path, default=Path.home()/'Datasets/Gazebo/models/legbot')
    parser.add_argument('--center-track', action='store_true',
                        help='Keep the old nominal support track. Recorded scans no longer apply.')
    args = parser.parse_args()
    run(args.scene, args.out, args.center_track)
