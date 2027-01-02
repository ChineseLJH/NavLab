"""Score the direct-mode tower trial after Gazebo exits. Never feed truth to tracking."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from tower import HEIGHT, MAP, PATH_HASH, PCT, Tracker, load_route


def world(points):
    # Initial anchor of the mapping acquisition, with all later map drift retained.
    root = Path(json.loads((PCT/'results.json').read_text())['source']).parent
    first = np.loadtxt(root/'frontend.tum', max_rows=1)
    gt = np.loadtxt(root/'ground_truth.tum')
    start, = gt[gt[:, 0] == first[0]]
    rot = Rotation.from_quat(start[4:])*Rotation.from_quat(first[4:]).inv()
    return rot.apply(points-first[1:4])+start[1:4]


def score(folder):
    raw = load_route()
    smoothed = (folder/'plugins.json').exists()
    path = np.loadtxt(folder/'reference.csv', delimiter=',') if smoothed else raw
    if (path.shape != raw.shape or not np.isfinite(path).all()
            or not np.allclose(path[[0, -1]], raw[[0, -1]]) or not np.array_equal(path[:, 2], raw[:, 2])):
        raise ValueError('Invalid reference or changed stair heights')
    tracker = Tracker(path)
    commands = np.loadtxt(folder/'control.csv', delimiter=',', ndmin=2)
    truth = np.loadtxt(folder/'truth.csv', delimiter=',', ndmin=2)
    matches = np.loadtxt(folder/'matches.csv', delimiter=',', dtype=str, ndmin=2)
    if (len(commands) < 20 or not np.all(np.diff(commands[:, 0]) > 0)
            or not np.all(commands[-20:, 11:15] == 0.) or not np.all(commands[-20:, 15] == 1)
            or np.any(np.diff(commands[:, 9]) < 0) or tracker.s[-1]-commands[-1, 9] > .20
            or not np.isfinite(truth).all() or not np.all(np.diff(truth[:, 0]) == 20_000_000)):
        raise ValueError('Incomplete trial')
    t = commands[:, 0]
    run = truth[(truth[:, 0] >= t[0]) & (truth[:, 0] <= t[-1])]
    if len(run) < 30 or run[0, 0]-t[0] > 2e7 or t[-1]-run[-1, 0] > 2e7:
        raise ValueError('Truth does not cover tracking interval')
    # Account for concurrent subscribers and shutdown, not samples after stopping.
    xyz = run[:, 1:4]
    still = float(np.linalg.norm(xyz[-25:]-xyz[-1], axis=1).max())
    end = np.linalg.norm(commands[-1, 2:5]-path[-1])
    if end >= .075 or still > .005 or xyz[-1, 2] < 4.5:
        raise ValueError('Not stopped at fourth-floor goal')
    ready = commands[:, 15] == 1
    _, unique = np.unique(commands[ready, 1], return_index=True)
    valid = commands[ready][unique]
    dist = valid[:, 10]
    goal = world(path[-1])
    # Fixed initial anchor is a diagnostic, not a drift-corrected target.
    target = np.r_[goal[:2], 4.44+.50]
    results = dict(version=1, map_id=MAP, map_sha256=json.loads((PCT/'results.json').read_text())['sha256'],
                   path_sha256=PATH_HASH, path_length_m=float(tracker.s[-1]), points=len(path),
                   sim_s=float((t[-1]-t[0])*1e-9), commands=len(t), holds=int((~ready).sum()),
                   matches=len(matches), accepted=int((matches[:, 1]=='accepted').sum()),
                   tracked_poses=len(valid), path_err_p95_m=float(np.percentile(dist, 95)),
                   path_err_max_m=float(dist.max()), estimated_end_error_m=float(end),
                   truth_length_m=float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
                   truth_start_m=xyz[0].tolist(), truth_end_m=xyz[-1].tolist(),
                   anchored_goal_m=goal.tolist(), fourth_floor_reference_m=target.tolist(),
                   anchored_xy_gap_m=float(np.linalg.norm(xyz[-1, :2]-goal[:2])),
                   still_radius_m=still, stages=[])
    for idx in (135, 357, 624, 711):
        j = int(np.searchsorted(commands[:, 9], tracker.s[idx])) if idx < 711 else len(t)-1
        k = np.argmin(abs(run[:, 0]-t[j]))
        results['stages'].append(dict(index=idx, time_s=float((t[j]-t[0])*1e-9),
                                      world_xyz_m=xyz[k].tolist()))
    original = Tracker(raw)
    errors = np.array([original.project(row[2:9])[0] for row in valid])
    from tower_plugins import Body, sweep
    from navlab_mapping.saved import read_map
    body = Body()
    tree = cKDTree(read_map(Path('maps')/MAP))
    gap = sweep(valid[:, 2:5]-[0., 0., HEIGHT], tree, body)
    yaw = np.unwrap(Rotation.from_quat(run[:, 4:8]).as_euler('ZYX')[:, 0])
    jerk = np.diff(xyz[::5, :2], n=3, axis=0)*1000.
    results.update(raw_p95_m=float(np.percentile(errors, 95)), raw_max_m=float(errors.max()),
                   xy_jerk_rms_m_s3=float(np.sqrt(np.mean(np.sum(jerk**2, axis=1)))),
                   yaw_total_deg=float(np.rad2deg(abs(np.diff(yaw)).sum())),
                   estimated_map_gap_m=float(gap.min()),
                   edges_below_margin=int(np.count_nonzero(gap <= body.reach)),
                   edges_inside_radius=int(np.count_nonzero(gap <= body.radius)))
    if smoothed:
        config = json.loads((folder/'plugins.json').read_text())
        mode = config.get('controller', 'mppi')  # v2 archives predate the selector
        if mode not in ('lookahead', 'mppi'):
            raise ValueError('Unknown tower controller')
        calls = np.loadtxt(folder/(mode+'.csv'), delimiter=',', ndmin=2)
        moving = np.any(commands[:, 11:15] != 0, axis=1)
        if (not np.isfinite(calls).all() or not np.isin(t[moving], calls[:, 0]).all()
                or not np.array_equal(np.unique(calls[:, 2]), np.arange(len(config['sections'])))):
            raise ValueError('Missing controller calls or sections')
        xy_speed = np.linalg.norm(commands[:, 11:13], axis=1)
        yaw_accel = np.abs(np.diff(commands[:, 14])) / (np.diff(t)*1e-9)
        results.update(version=3, controller=mode, controller_calls=len(calls),
                       reference_sha256=sha256((folder/'reference.csv').read_bytes()).hexdigest(),
                       command_xy_mean_m_s=float(xy_speed.mean()),
                       command_yaw_accel_p95_rad_s2=float(np.percentile(yaw_accel, 95)),
                       controller_p95_ms=float(np.percentile(calls[:, 1], 95)*1e-6),
                       reference_max_shift_m=float(np.linalg.norm(raw-path, axis=1).max()))
        if mode == 'mppi':
            results.update(mppi_calls=len(calls), mppi_p95_ms=results['controller_p95_ms'])
    log = json.dumps(results, indent=2, allow_nan=False)
    return log


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path, help='Write a separate audit without replacing an earlier score')
    args = parser.parse_args()
    log = score(args.folder)
    with (args.output or args.folder/'score.json').open('x') as stream:
        stream.write(log+'\n')
    print(log)
