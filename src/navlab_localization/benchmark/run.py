"""Replay a Gazebo archive against a separately recorded map."""
import argparse
import json
import multiprocessing
from pathlib import Path
import resource
import time

import numpy as np
from scipy.spatial.transform import Rotation

from navlab_localization.bbs import bbs_settings, localizer_from_map
from navlab_localization.registration import IDENTITY, METHODS, settings
from navlab_mapping.i18n import tr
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
        raise ValueError(tr('Missing exact timestamps in {0}').format(path))
    return matrices(poses[indices])


def reference(folder, info, query, stamps):
    # Keep the same map-to-world transform for every evaluated method.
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
        raise ValueError(tr('Incomplete or invalid registration output'))
    offsets = matrices(checked(rows[:, 5:], len(sampled)))
    previous = np.concatenate((np.eye(4)[None], offsets[:-1]))
    rejected = rows[:, 1] == 0
    if not np.allclose(offsets[rejected], previous[rejected]):
        raise ValueError(tr('Rejected estimate changed map to odom transform'))
    # A correction takes effect at its own stamp. No interpolation from future scans.
    indices = np.searchsorted(sampled, stamps, side='right') - 1
    return offsets[indices] @ odom


def replay(method, ref, config, out, sampled, poses, init, bbs_config):
    # No truth input. A fresh process per method isolates native state and peak RSS.
    initial = IDENTITY if init == 'identity' else None
    with localizer_from_map(method, ref, config, initial, bbs_config) as tracker, (
            out / f'{method}.txt').open('x') as log, (out / f'{method}.jsonl').open('x') as diagnostics:
        for i, (stamp, pose) in enumerate(zip(sampled, poses, strict=True)):
            scan = read_xyz(out / 'pcd' / f'{i}.pcd')
            start, cpu = time.monotonic_ns(), time.process_time_ns()
            match = tracker.update(stamp, pose, scan)
            elapsed, cpu_ms = (time.monotonic_ns()-start)/1e6, (time.process_time_ns()-cpu)/1e6
            rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            if tracker.map_odom is not None:
                print(stamp, int(match.accepted), elapsed, cpu_ms, rss, *tracker.map_odom, file=log)
            print(json.dumps(dict(stamp_ns=stamp, status=match.status, iterations=match.iterations,
                                  inliers=match.inliers, score=match.score, elapsed_ms=elapsed,
                                  cpu_ms=cpu_ms, rss_kib=rss, bbs_score=match.bbs_score,
                                  bbs_ms=match.bbs_ms), allow_nan=False), file=diagnostics)


def summarize(out, method, init, sampled, stamps, odom, truth):
    """Count all attempts for timing, but score only poses with a defined correction."""
    attempts = [json.loads(line) for line in (out / f'{method}.jsonl').read_text().splitlines()]
    if not np.array_equal([a['stamp_ns'] for a in attempts], sampled):
        raise ValueError(tr('Missing or out-of-order registration diagnostics'))
    accepted = [a['status'] == 'accepted' for a in attempts]
    skipped = 0 if init == 'identity' else next((i for i, ok in enumerate(accepted) if ok), len(attempts))
    elapsed = [a['elapsed_ms'] for a in attempts]
    stats = dict(accepted=sum(accepted), skipped_updates=skipped,
                 p50_ms=np.median(elapsed), p95_ms=np.percentile(elapsed, 95),
                 cpu_mean_ms=np.mean([a['cpu_ms'] for a in attempts]),
                 rss_mib=max(a['rss_kib'] for a in attempts)/1024)
    output = out / f'{method}.txt'
    if skipped == len(attempts):
        if output.stat().st_size:
            raise ValueError(tr('Uninitialized replay has a correction'))
        return dict(stats, status='uninitialized')
    rows = np.loadtxt(output, ndmin=2)
    if rows.shape != (len(attempts) - skipped, 12) or not np.array_equal(rows[:, 1], accepted[skipped:]):
        raise ValueError(tr('Corrections disagree with registration diagnostics'))
    first = int(np.searchsorted(stamps, sampled[skipped]))
    trajectory = propagate(rows, sampled[skipped:], stamps[first:], odom[first:])
    save_tum(out / f'{method}.tum', stamps[first:], as_tum(trajectory))
    return dict(stats, first_stamp_ns=int(stamps[first]), **errors(trajectory, truth[first:]))


def run(args):
    folder = resolve_map(args.map)
    info = check(folder)
    if len(set(args.methods)) != len(args.methods):
        raise ValueError(tr('Duplicate method'))
    options = {name: settings(name, args.config) for name in args.methods}
    search = bbs_settings(args.bbs_config) if args.init == '3d_bbs' else None
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    (out / 'pcd').mkdir()
    meta = dict(map=info['id'], sha256=info['sha256'], source_run=info['source_run'])
    sampled, poses = archived(args.query, out, meta, sample_stride=args.stride)
    if (not meta['bag'] or not info['source'].get('bag')
            or Path(meta['bag']).resolve() == Path(info['source']['bag']).resolve()
            or meta['frames'] != ['odom', 'base_link']):
        raise ValueError(tr('Expected independent frontend bag in odom and base_link'))
    stamps, raw = read_tum(args.query / 'frontend.tum')
    odom = matrices(raw)
    truth = reference(folder, info, args.query, stamps)
    save_tum(out / 'truth.tum', stamps, as_tum(truth))
    save_tum(out / 'lio.tum', stamps, raw)
    scores = {'lio': errors(odom, truth)} if args.init == 'identity' else {}
    meta.update(init=args.init, bbs=search, poses=len(raw), updates=len(sampled), results=scores, options=options)
    for method in args.methods:
        print(tr('Running {0}').format(method), flush=True)
        worker = multiprocessing.get_context('spawn').Process(
            target=replay, args=(method, info['id'], args.config, out, sampled, poses,
                                 args.init, args.bbs_config))
        worker.start()
        worker.join()
        if worker.exitcode:
            raise RuntimeError(tr('{0} exited with code {1}').format(method, worker.exitcode))
        scores[method] = summarize(out, method, args.init, sampled, stamps, odom, truth)
    (out / 'results.json').write_text(json.dumps(meta, indent=2, allow_nan=False) + '\n')
    print(json.dumps(scores, indent=2))
    print(tr('Localization replay results · {0}').format(out / 'results.json'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=tr('Replay a Gazebo archive against a separately recorded map.'))
    parser.add_argument('map', help=tr('Exported map, e.g. building_full/v001'))
    parser.add_argument('query', type=Path, help=tr('Independent frontend archive with clouds and ground truth'))
    parser.add_argument('output', type=Path, help=tr('New result directory'))
    parser.add_argument('--stride', type=int, default=10)
    parser.add_argument('--methods', nargs='+', choices=METHODS, default=list(METHODS))
    parser.add_argument('--init', choices=['3d_bbs', 'identity'], default='3d_bbs')
    parser.add_argument('--bbs-config', type=Path, help=tr('Alternative bbs.yaml'))
    parser.add_argument('--config', type=Path, help=tr('Alternative registration.yaml'))
    try:
        run(parser.parse_args())
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))
