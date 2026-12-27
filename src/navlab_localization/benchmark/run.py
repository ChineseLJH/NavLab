"""Replay a same-start Gazebo archive against a separately recorded map."""
import argparse
import json
import multiprocessing
from pathlib import Path
import resource
import time

import numpy as np
from scipy.spatial.transform import Rotation

from navlab_localization.registration import IDENTITY, METHODS, Localizer, Registration, settings
from navlab_mapping.saved import read_xyz
from navlab_mapping.catalog import check, resolve_map
from navlab_mapping.offline import archived, checked, read_tum, save_tum


def matrices(poses):
    result = np.tile(np.eye(4), (len(poses), 1, 1))
    result[:, :3, 3] = poses[:, :3]
    result[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
    return result


def as_tum(poses):
    return np.column_stack((poses[:, :3, 3], Rotation.from_matrix(poses[:, :3, :3]).as_quat()))


def exact_truth(path, stamps):
    times, poses = read_tum(path)
    indices = np.searchsorted(times, stamps)
    if np.any(indices >= len(times)) or not np.array_equal(np.asarray(times)[indices], stamps):
        raise ValueError(f'Missing exact timestamps in {path}')
    return matrices(poses[indices])


def reference(folder, info, query, stamps):
    # A single fixed coordinate transform for every method, including raw LIO.
    times, poses = read_tum(folder / info['trajectory'])
    truth = exact_truth(Path(info['source_run']) / 'ground_truth.tum', times[:1])
    origin = matrices(np.asarray([info['map_from_source_xyz_xyzw']]))[0]
    map_world = origin @ matrices(poses[:1])[0] @ np.linalg.inv(truth[0])
    return map_world @ exact_truth(query / 'ground_truth.tum', stamps)


def errors(poses, truth):
    distance = np.linalg.norm(poses[:, :3, 3] - truth[:, :3, 3], axis=1) * 100
    relative = truth[:, :3, :3].transpose(0, 2, 1) @ poses[:, :3, :3]
    angle = np.degrees(Rotation.from_matrix(relative).magnitude())
    return dict(rmse_cm=np.sqrt(np.mean(distance**2)), p95_cm=np.percentile(distance, 95),
                peak_cm=distance.max(), end_cm=distance[-1], rotation_rmse_deg=np.sqrt(np.mean(angle**2)))


def propagate(rows, sampled, stamps, odom):
    if (rows.shape != (len(sampled), 12) or not np.isfinite(rows).all()
            or not np.array_equal(rows[:, 0], sampled) or not np.isin(rows[:, 1], [0, 1]).all()
            or sampled[0] != stamps[0]):
        raise ValueError('Incomplete or invalid registration output')
    offsets = matrices(checked(rows[:, 5:], len(sampled)))
    previous = np.concatenate((np.eye(4)[None], offsets[:-1]))
    rejected = rows[:, 1] == 0
    if not np.allclose(offsets[rejected], previous[rejected]):
        raise ValueError('Rejected estimate changed map to odom transform')
    # A correction takes effect at its own stamp. No interpolation from future scans.
    indices = np.searchsorted(sampled, stamps, side='right') - 1
    return offsets[indices] @ odom


def replay(method, folder, config, out, sampled, poses):
    # No truth input. A fresh process per method isolates native state and peak RSS.
    with Registration(method, read_xyz(folder / 'map.pcd'), config) as adapter, (
            out / f'{method}.txt').open('x') as log, (out / f'{method}.jsonl').open('x') as diagnostics:
        tracker = Localizer(adapter, IDENTITY)
        for i, (stamp, pose) in enumerate(zip(sampled, poses, strict=True)):
            scan = read_xyz(out / 'pcd' / f'{i}.pcd')
            start, cpu = time.monotonic_ns(), time.process_time_ns()
            match = tracker.update(stamp, pose, scan)
            elapsed, cpu_ms = (time.monotonic_ns()-start)/1e6, (time.process_time_ns()-cpu)/1e6
            rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            print(stamp, int(match.accepted), elapsed, cpu_ms, rss, *tracker.map_odom, file=log)
            print(json.dumps(dict(stamp_ns=stamp, status=match.status, iterations=match.iterations,
                                  inliers=match.inliers, score=match.score), allow_nan=False), file=diagnostics)


def run(args):
    folder = resolve_map(args.map)
    info = check(folder)
    if len(set(args.methods)) != len(args.methods):
        raise ValueError('Duplicate method')
    options = {name: settings(name, args.config) for name in args.methods}
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    (out / 'pcd').mkdir()
    meta = dict(map=info['id'], sha256=info['sha256'], source_run=info['source_run'])
    sampled, poses = archived(args.query, out, meta, sample_stride=args.stride)
    if (not meta['bag'] or not info['source'].get('bag')
            or Path(meta['bag']).resolve() == Path(info['source']['bag']).resolve()
            or meta['frames'] != ['odom', 'base_link']):
        raise ValueError('Expected independent frontend bag in odom and base_link')
    stamps, raw = read_tum(args.query / 'frontend.tum')
    odom = matrices(raw)
    truth = reference(folder, info, args.query, stamps)
    save_tum(out / 'truth.tum', stamps, as_tum(truth))
    save_tum(out / 'lio.tum', stamps, raw)
    scores = {'lio': errors(odom, truth)}
    meta.update(poses=len(raw), updates=len(sampled), results=scores, options=options)
    for method in args.methods:
        print(f'Running {method}', flush=True)
        output = out / f'{method}.txt'
        worker = multiprocessing.get_context('spawn').Process(
            target=replay, args=(method, folder, args.config, out, sampled, poses))
        worker.start()
        worker.join()
        if worker.exitcode:
            raise RuntimeError(f'{method} exited with code {worker.exitcode}')
        rows = np.loadtxt(output, ndmin=2)
        trajectory = propagate(rows, sampled, stamps, odom)
        save_tum(out / f'{method}.tum', stamps, as_tum(trajectory))
        scores[method] = dict(errors(trajectory, truth), accepted=int(rows[:, 1].sum()),
                              p50_ms=np.median(rows[:, 2]), p95_ms=np.percentile(rows[:, 2], 95),
                              cpu_mean_ms=rows[:, 3].mean(), rss_mib=rows[:, 4].max()/1024)
    (out / 'results.json').write_text(json.dumps(meta, indent=2, allow_nan=False) + '\n')
    print(json.dumps(scores, indent=2))
    print(f'定位复测结果 · {out / "results.json"}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', help='Exported map, e.g. building_full/v001')
    parser.add_argument('query', type=Path, help='Independent frontend archive with clouds and ground truth')
    parser.add_argument('output', type=Path, help='New result directory')
    parser.add_argument('--stride', type=int, default=10)
    parser.add_argument('--methods', nargs='+', choices=METHODS, default=list(METHODS))
    parser.add_argument('--config', type=Path, help='Alternative registration.yaml')
    try:
        run(parser.parse_args())
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))
