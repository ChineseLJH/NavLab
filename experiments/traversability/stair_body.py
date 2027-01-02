"""Offline swept-cylinder audit against the BuildingFull staircase collision mesh."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from footprint import Body

MODEL = {
    'BuildingFull/model.sdf': '9fbd782672d5a507cfb83a1723c03dcfbde79626ede4bc84f136db553c0a31ca',
    'Building/model.sdf': 'fce280e87255d856d412697216c48f573f99e200fceb7e75e11094789e26e3d9',
    'Building.dae': '40656559c56f37320789c779e59f7db4d4d3d7fcb4387cbaff3010d2cbe9fdc0',
}
EPS = 1e-9


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def mesh(folder):
    # These two SDFs place a unit-scale Z-up DAE with translation only.
    for file, expected in MODEL.items():
        if digest(folder/file) != expected:
            raise ValueError(f'Unexpected BuildingFull resource: {file}')
    include = ET.parse(folder/'BuildingFull/model.sdf').findtext('.//include/pose')
    link = ET.parse(folder/'Building/model.sdf').findtext('.//link/pose')
    origin = np.fromstring(include, sep=' ')[:3] + np.fromstring(link, sep=' ')[:3]
    root = ET.parse(folder/'Building.dae').getroot()
    for element in root.iter():
        element.tag = element.tag.split('}')[-1]
    geometries = {}
    for geo in root.findall('.//geometry'):
        src = geo.find(".//vertices/input[@semantic='POSITION']").get('source')[1:]
        coords = geo.findtext(f".//source[@id='{src}']/float_array")
        xyz = np.fromstring(coords, sep=' ').reshape(-1, 3)
        indices = []
        for group in geo.findall('.//triangles'):
            stride = 1 + max(int(i.get('offset')) for i in group.findall('input'))
            j = int(group.find("input[@semantic='VERTEX']").get('offset'))
            indices.append(np.fromstring(group.findtext('p'), sep=' ', dtype=int).reshape(-1, 3, stride)[:, :, j])
        geometries[geo.get('id')] = xyz[np.vstack(indices)]

    def visit(node, parent):
        for child in node.findall('node'):
            matrix = parent @ np.fromstring(child.findtext('matrix'), sep=' ').reshape(4, 4)
            for geom in child.findall('instance_geometry'):
                yield geometries[geom.get('url')[1:]] @ matrix[:3, :3].T + matrix[:3, 3]
            yield from visit(child, matrix)

    triangles = np.concatenate(list(visit(root.find('.//visual_scene'), np.eye(4)))) + origin
    if triangles.shape != (16448, 3, 3):
        raise ValueError('Unexpected Building mesh')
    return triangles


def dot(a, b):
    return np.einsum('...i,...i->...', a, b)


def cross2(a, b):
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]


def disk_extrema(tri, radius):
    """Z range over a closed disk for each triangle, including vertical faces."""
    # Edge endpoints clipped to the disk include all vertices inside the disk.
    d = np.roll(tri, -1, axis=1) - tri
    p, v = tri[:, :, :2], d[:, :, :2]
    vv = dot(v, v)
    pv = dot(p, v)
    delta = radius**2 * vv - cross2(p, v)**2
    root = np.sqrt(np.maximum(0., delta))
    den = np.where(vv > 0., vv, 1.)
    a = np.maximum(0., (-pv-root)/den)
    b = np.minimum(1., (-pv+root)/den)
    vertical = vv == 0
    b[vertical] = 1.
    valid = np.where(vertical, dot(p, p) <= radius**2 + EPS,
                     (delta >= -EPS*vv) & (a <= b + EPS))
    z0 = tri[:, :, 2] + a*d[:, :, 2]
    z1 = tri[:, :, 2] + b*d[:, :, 2]
    low = np.where(valid, np.minimum(z0, z1), np.inf).min(1)
    high = np.where(valid, np.maximum(z0, z1), -np.inf).max(1)
    # On an inclined face the extremum can be on the circle inside the face.
    # For a horizontal face the centre suffices if no edge crosses the disk.
    n = np.cross(d[:, 0], d[:, 1])
    nz = n[:, 2]
    nz_ok = np.abs(nz) > 1e-14
    grad = -n[:, :2] / np.where(nz_ok, nz, 1.)[:, None]
    norm = np.linalg.norm(grad, axis=1)
    offset = radius * grad / np.where(norm > 0., norm, 1.)[:, None]
    for xy in (offset, -offset):
        inside = nz_ok & (cross2(v, xy[:, None]-p)*np.sign(nz[:, None]) >= -1e-12).all(1)
        z = tri[:, 0, 2] + dot(grad, xy-p[:, 0])
        low = np.where(inside, np.minimum(low, z), low)
        high = np.where(inside, np.maximum(high, z), high)
    return low, high


# In the translating body's frame each triangle sweeps a convex triangular prism.
# Its intersection with the disk extrusion is convex, hence fills one Z interval.
FACES = np.array([[0, 1, 2], [3, 4, 5], [0, 1, 4], [4, 3, 0],
                  [1, 2, 5], [5, 4, 1], [2, 0, 3], [3, 5, 2]])


def intervals(tri, start, end, radius):
    points = np.concatenate([tri-start[:, None], tri-end[:, None]], axis=1)
    lo, hi = disk_extrema(points[:, FACES].reshape(-1, 3, 3), radius)
    return lo.reshape(-1, 8).min(1), hi.reshape(-1, 8).max(1)


def candidates(tri, path, reach):
    # Coarse blocks avoid constructing the full path x mesh array.
    lo, hi = tri.min(1), tri.max(1)
    a = np.minimum(path[:-1], path[1:]) - [reach, reach, .4]
    b = np.maximum(path[:-1], path[1:]) + [reach, reach, 1.6]
    for i in range(0, len(a), 32):
        left, right = a[i:i+32], b[i:i+32]
        ix, = np.where(((hi >= left.min(0)) & (lo <= right.max(0))).all(1))
        seg, face = np.where(((hi[ix] >= left[:, None]) & (lo[ix] <= right[:, None])).all(2))
        if len(seg):
            yield seg+i, ix[face]


def clearance(tri, path, body):
    """For each segment keep signed bottom/top gaps and the middle-band hit flag."""
    mid = (body.bottom + body.top) / 2
    result = np.full((len(path)-1, 4), np.inf)
    # Ground plane z=0 in the flat arena.
    result[:, 0] = np.minimum(path[:-1, 2], path[1:, 2]) + body.bottom
    result[:, 2:] = 0.
    for seg, face in candidates(tri, path, body.reach):
        for radius in (body.radius, body.reach):
            lo, hi = intervals(tri[face], path[seg], path[seg+1], radius)
            if radius == body.radius:
                np.minimum.at(result[:, 0], seg, np.where(hi < mid, body.bottom-hi, np.inf))
                np.minimum.at(result[:, 1], seg, np.where(lo > mid, lo-body.top, np.inf))
                np.maximum.at(result[:, 2], seg, (lo <= mid) & (hi >= mid))
            else:
                np.maximum.at(result[:, 3], seg, (lo <= body.top+EPS) & (hi >= body.bottom-EPS))
    return result


def middle_gap(tri, path, body):
    """Exact radial gap at one body cross-section within a 1 m search radius."""
    mid = (body.bottom + body.top) / 2
    u, v = np.array([[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3],
                     [0, 3], [1, 4], [2, 5]]).T
    pairs = np.triu_indices(9, 1)
    result = np.full(len(path)-1, np.inf)
    for seg, face in candidates(tri, path, 1.):
        mask = ((tri[face, :, 2].min(1) <= mid + np.maximum(path[seg, 2], path[seg+1, 2])) &
                (tri[face, :, 2].max(1) >= mid + np.minimum(path[seg, 2], path[seg+1, 2])))
        if not mask.any():
            continue
        seg, face = seg[mask], face[mask]
        hull = np.concatenate([tri[face]-path[seg, None], tri[face]-path[seg+1, None]], axis=1)
        a, d = hull[:, u], hull[:, v]-hull[:, u]
        height = mid-a[:, :, 2]
        with np.errstate(invalid='ignore', divide='ignore'):
            t = height/d[:, :, 2]
        # A coplanar triangle may have no crossing edges. Include all its vertices.
        t = np.where(height == 0., 0., t)
        valid = (t >= 0.) & (t <= 1.)
        pts = a[:, :, :2]+np.where(valid, t, 0.)[:, :, None]*d[:, :, :2]
        # Nearest point lies on a chord, unless the section surrounds the axis.
        q = pts[:, pairs[0]]
        w = pts[:, pairs[1]] - q
        s = np.clip(-dot(q, w)/np.maximum(dot(w, w), 1e-30), 0., 1.)
        ds = np.linalg.norm(q+w*s[:, :, None], axis=2)
        ds[~(valid[:, pairs[0]] & valid[:, pairs[1]])] = np.inf
        if not np.all(valid.any(1)):
            raise ValueError('No section through prism')
        angles = np.arctan2(pts[:, :, 1], pts[:, :, 0])
        angles[~valid] = np.inf
        angles.sort(axis=1)
        n = valid.sum(1)
        angles = np.where(np.isfinite(angles), angles, angles[:, :1]+2*np.pi)
        wrap = angles[:, 0]+2*np.pi-angles[np.arange(len(seg)), n-1]
        inside = (np.diff(angles, axis=1).max(1) <= np.pi) & (wrap <= np.pi)
        nearest = np.minimum(ds.min(1), np.where(valid, np.linalg.norm(pts, axis=2), np.inf).min(1))
        np.minimum.at(result, seg, np.where(inside, 0., nearest))
    result[result > 1.] = np.inf
    return result-body.radius


def support_height(tri, path):
    """Diagnostic only. Highest mesh hit under the centre within +/-35 cm."""
    result = np.full(len(path), -np.inf)
    result[np.abs(path[:, 2]) <= .35] = 0.
    for idx, face in candidates(tri, np.vstack((path, path[-1])), 0.):
        p = tri[face, 0]
        a, b = tri[face, 1]-p, tri[face, 2]-p
        xy = path[idx]-p
        den = cross2(a, b)
        safe = np.where(np.abs(den) > 1e-12, den, 1.)
        u = cross2(xy, b)/safe
        v = cross2(a, xy)/safe
        z = p[:, 2]+u*a[:, 2]+v*b[:, 2]
        valid = ((np.abs(den) > 1e-12) & (u >= 0.) & (v >= 0.) & (u+v <= 1.) &
                 (np.abs(z-path[idx, 2]) <= .35))
        np.maximum.at(result, idx[valid], z[valid])
    if not np.isfinite(result).all():
        raise ValueError('Missing centre support')
    return result


def assess(tri, path, body, out, key):
    values = clearance(tri, path, body)
    lateral = middle_gap(tri, path, body)
    np.testing.assert_array_equal(lateral <= EPS, values[:, 2] > 0.)
    hit = (values[:, :2].min(1) <= EPS) | (values[:, 2] > 0)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    np.savetxt(out/(key+'.csv'), np.column_stack([s[:-1], path[:-1], path[1:], values, lateral]),
               delimiter=',', fmt='%.9g', comments='',
               header='s,x,y,z,next_x,next_y,next_z,bottom,top,mid_hit,expanded_hit,mid_gap')
    def worst(col):
        i = int(np.argmin(col))
        return dict(gap_m=float(col[i]) if np.isfinite(col[i]) else None,
                    segment=i, xyz_m=path[i].tolist(), next_xyz_m=path[i+1].tolist())
    row = dict(segments=len(hit), hit_segments=int(hit.sum()), mid_hits=int(values[:, 2].sum()),
               expanded_hits=int(values[:, 3].sum()), bottom=worst(values[:, 0]),
               top=worst(values[:, 1]), middle=worst(lateral))
    if np.any(hit & (values[:, 3] == 0)):
        raise ValueError('Inconsistent expanded sweep')
    print(key, row, flush=True)
    return row


def resample(points):
    return np.vstack([np.linspace(a, b, max(1, int(np.ceil(np.linalg.norm(b-a)/.025))), endpoint=False)
                      for a, b in zip(points, points[1:])] + [points[-1:]])


def run(folder, scene, out):
    meta = json.loads((folder/'results.json').read_text())
    source = Path(meta['source'])
    if (meta['sha256'] != 'bfdd810e0c6c63806ffabc5facb885c8924d064830f7b7f61b11c74cad4e55f5'
            or digest(source) != meta['sha256'] or meta['body_m'] != asdict(Body())):
        raise ValueError('Expected north_loops_50 v2 and the standard body')
    track = Path(json.loads(source.with_name('run.json').read_text())['input_run'])
    pose = np.loadtxt(track/'frontend.tum', max_rows=1)
    truth = np.loadtxt(track/'ground_truth.tum')
    first, = truth[truth[:, 0] == pose[0]]
    rot = Rotation.from_quat(first[4:]) * Rotation.from_quat(pose[4:]).inv()
    if not np.allclose(first[1:4], [-26., 6., .5]) or not np.allclose(np.diff(truth[:, 0]), .02):
        raise ValueError('Unexpected recording origin or rate')
    tri = mesh(scene)
    body = Body()
    out.mkdir(parents=True, exist_ok=False)
    inputs = [folder/'results.json', track/'frontend.tum', track/'ground_truth.tum']
    results = {}
    for key in ('1to4', '4to1'):
        file = folder/(key+'.csv')
        inputs.append(file)
        path = np.loadtxt(file, delimiter=',', skiprows=1)
        if not np.isclose(np.linalg.norm(np.diff(path, axis=0), axis=1).sum(), meta['queries'][key]['length_m']):
            raise ValueError('Unexpected path')
        world = rot.apply(resample(path)-pose[1:4]) + first[1:4]
        results[key] = assess(tri, world, body, out, key)
        projected = world.copy()
        projected[:, 2] = support_height(tri, world)
        results[key+'_surface'] = assess(tri, projected, body, out, key+'_surface')
    results['recording'] = assess(tri, truth[:, 1:4]-[0., 0., .5], body, out, 'recording')
    report = dict(version=1, model_sha256=MODEL, body_m=asdict(body), map_sha256=meta['sha256'],
                  inputs_sha256={str(f): digest(f) for f in inputs}, results=results)
    (out/'results.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--folder', type=Path, default=Path('data/navigation/20270102_north_loops_v2/pct'))
    parser.add_argument('--scene', type=Path, default=Path.home()/'Datasets/Gazebo/models/legbot')
    args = parser.parse_args()
    run(args.folder, args.scene, args.out)
