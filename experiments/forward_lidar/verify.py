"""Audit BuildingFull MCAPs against same-stamp simulator odometry."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from sensor_msgs.msg import PointCloud2
from mounting import DEFAULT_PITCH, add_mount, coefficients
from route import DEFAULT_HEIGHT, add_height, flight_route

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1] / 'src'
sys.path[:0] = [str(SRC/'navlab_simulation/test'), str(SRC/'navlab_mapping')]
from check_bag import read_bag, audit
from navlab_mapping.snapshots import messages
from navlab_mapping.recorder import xyz, transform


def imu_check(imu, truth):
    # Compare each interior odometry pose with the corresponding IMU reading.
    # Position second differences approximate world acceleration over +/-20 ms.
    h = .02
    pos = truth[:, 2:5]
    q = truth[:, 5:]
    np.testing.assert_allclose(np.linalg.norm(q, axis=1), 1., atol=1e-5)
    q = q * np.r_[1, np.cumprod(np.sign((q[1:]*q[:-1]).sum(1)))][:, None]
    dq = (q[2:]-q[:-2])/(2*h)
    v, w = q[1:-1, :3], q[1:-1, 3:]
    omega = 2*(w*dq[:, :3] - v*dq[:, 3:] - np.cross(v, dq[:, :3]))
    force = np.diff(pos, n=2, axis=0)/h**2 + [0, 0, 9.81]
    expected = force + 2*np.cross(v, np.cross(v, force) - w*force)
    stamps = truth[1:-1, 0]
    idx = np.searchsorted(imu[:, 0], stamps)
    np.testing.assert_array_equal(imu[idx, 0], stamps)
    errors = imu[idx, 2:] - np.column_stack((expected, omega))
    # Confirm stationarity independently at both ends before measuring noise.
    rest = np.zeros(len(imu), dtype=bool)
    for endpoint in [0, -1]:
        t = truth[endpoint, 0]
        window = truth[abs(truth[:, 0]-t) <= 1.5e9, 2:]
        np.testing.assert_allclose(np.ptp(window, axis=0), 0, atol=1e-5)
        rest |= abs(imu[:, 0]-t) <= 1.5e9
    mu, sigma = imu[rest, 2:].mean(0), imu[rest, 2:].std(0)
    rmse = np.sqrt((errors**2).mean(0))
    print('rest mean, sigma, trajectory RMSE (accel XYZ, gyro XYZ)', mu, sigma, rmse)
    np.testing.assert_allclose(mu[:3], [0, 0, 9.81], atol=.004)
    np.testing.assert_allclose(mu[3:], 0, atol=.0003)
    np.testing.assert_allclose(sigma, [.00980665]*3+[.000785398]*3, rtol=.20)
    if max(rmse[:3]) > .05 or max(rmse[3:]) > .01:
        raise ValueError('Check IMU alignment against odometry')
    return dict(static_samples=int(rest.sum()), mean=mu.tolist(), std=sigma.tolist(),
                rmse=rmse.tolist(), peak_abs=np.max(abs(imu[:, 2:]), axis=0).tolist())


def inspect_clouds(bag, truth, pitch_deg=DEFAULT_PITCH):
    # Same inset probes as traversability/audit.py, fixed to the building.
    sys.path.insert(0, str(HERE.parent/'traversability'))
    from audit import FLIGHTS
    surface = [np.zeros((n, 16, 5), bool) for *_, n in FLIGHTS]
    poses = dict(zip(truth[:, 0], truth[:, 2:].copy()))
    limits = []
    c, s = coefficients(pitch_deg)
    counts = []
    for stamp, msg in messages(bag, '/lidar/points', PointCloud2):
        local = xyz(msg)
        counts.append((msg.height * msg.width, len(local)))
        if not len(local):
            raise ValueError(f'Empty cloud at {stamp}')
        if pitch_deg == 180:
            angle = np.degrees(np.arctan2(local[:, 2], np.hypot(local[:, 0], local[:, 1])))
        else:
            # Project back onto the native scan axes. Sensor elevation limits
            # remain fixed even though body elevation now varies with azimuth.
            x, y, z = local.T
            angle = np.degrees(np.arctan2(s*x+c*z, np.hypot(c*x-s*z, y)))
        limits.append((angle.min(), angle.max()))
        pose = poses[stamp].copy()
        # FLIGHTS are fixed in the 04 frame for every scanner height.
        pose[:3] -= [-26, 6, .7]
        x, y, z = transform(local, pose).T
        for cells, (cx, cy, step, cz, n) in zip(surface, FLIGHTS):
            mask = (abs(x-cx)<.8) & (z<pose[2]) & (abs(y)<10)
            dx = x[mask]-cx
            i = np.rint((y[mask]-cy)/step).astype(int)
            dy = y[mask]-cy-step*i
            dz = z[mask]-cz-.13636*i
            keep = (i>=0) & (i<n) & (abs(dy)<.25) & (abs(dz)<.025)
            cells[i[keep], ((dx[keep]+.8)*10).astype(int), ((dy[keep]+.25)*10).astype(int)] = True
    bounds = np.array(limits)
    extent = [float(bounds.min()), float(bounds.max())]
    np.testing.assert_allclose(extent, [-52., 7.] if pitch_deg == 180 else [-7., 52.], atol=.02)
    key = {180: 'body_elevation_deg', 90: 'forward_angle_deg'}.get(pitch_deg, 'native_elevation_deg')
    counts = np.asarray(counts)
    return {key: extent, 'pitch_deg': pitch_deg, 'points_total': int(counts[:, 0].sum()),
            'points_finite': int(counts[:, 1].sum()), 'min_finite_per_scan': int(counts[:, 1].min()),
            'covered_cells': [cells.sum((1, 2)).tolist() for cells in surface]}


def verify(bag, direction, pitch_deg=DEFAULT_PITCH, height_m=DEFAULT_HEIGHT, route_name='north'):
    streams = read_bag(bag)
    audit(streams)
    truth, imu = streams['/ground_truth/odom'], streams['/lidar/imu']
    pos = truth[:, 2:5]
    route = flight_route(route_name, direction, height_m)
    points = route['waypoints']
    np.testing.assert_allclose(pos[0], points[0], atol=.01)
    index = 0
    for target in points:
        hits = np.flatnonzero(np.linalg.norm(pos[index:]-target, axis=1)<route['pos_tol'])
        if not len(hits):
            raise ValueError(f'Missed waypoint {target}')
        index += hits[0]+1
    result = dict(bag=bag.name, height_m=height_m, counts={k: len(v) for k,v in streams.items()},
                  distance_m=float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum()),
                  start=pos[0].tolist(), end=pos[-1].tolist(),
                  imu=imu_check(imu, truth), **inspect_clouds(bag, truth, pitch_deg))
    print(json.dumps(result, indent=2))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('direction', choices=['ascent', 'descent'])
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    add_mount(parser)
    add_height(parser)
    args = parser.parse_args()
    result = verify(args.bag, args.direction, args.pitch_deg, args.height_m)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2)
        out.write('\n')
