"""Run five mapping routes and evaluate their common, exact scan timestamps."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys

import yaml

from navlab_mapping.i18n import tr
from navlab_mapping.kiss_native import prepared_root
from navlab_mapping.offline import execute, parse_args, read_tum, run_native

LIO = ('pointlio', 'fastlio2', 'dlio')
NATIVE = ('glim', 'kiss_slam')


def common_stamps(paths, stride):
    if stride < 1:
        raise ValueError(tr('Stride must be positive'))
    sequences = [read_tum(path)[0] for path in paths]
    shared = set(sequences[0]).intersection(*sequences[1:])
    selected = sorted(shared)[::stride]
    if len(selected) < 55:
        raise ValueError(tr('Only {0} selected scans, HBA requires at least 55').format(len(selected)))
    return selected, len(shared)


def collect(bag, root, limit):
    trajectories = {}
    for name in LIO:
        print(tr('Collecting {0}').format(name), flush=True)
        dest = root / 'raw' / name
        cmd = ['./navlab.sh', name, f'bag:={bag}', 'archive_stride:=1', 'rviz:=false',
               'startup_delay:=0', f'frames:={limit}', f'output:={dest}']
        with (root / f'{name}.log').open('x') as log:
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
        manifest, = dest.glob('*/run.json')
        run = json.loads(manifest.read_text())
        if run['status'] not in ('complete', 'limited') or run['archive_stride'] != 1:
            raise ValueError(tr('Incomplete frontend archive in {0}').format(manifest))
        trajectories[name] = manifest.parent / 'frontend.tum'
    for name in NATIVE:
        print(tr('Collecting {0}').format(name), flush=True)
        dest = root / 'raw' / name
        dest.mkdir()
        info = {}
        trajectories[name] = run_native(name, bag, dest, limit, info)
        (dest / 'native.json').write_text(json.dumps(info, indent=2) + '\n')
    return trajectories


def run_batch(args, root, state):
    trajectories = collect(args.bag, root, args.frames)
    before = {
        'glim': trajectories['glim'].with_name('odom_lidar.txt'),
        'kiss_slam': trajectories['kiss_slam'].with_name('before.tum'),
    }
    selected, count = common_stamps([*trajectories.values(), *before.values()], args.stride)
    truth = trajectories['pointlio'].with_name('ground_truth.tum')
    if not set(selected).issubset(read_tum(truth)[0]):
        raise ValueError(tr('Reference trajectory does not cover all selected timestamps'))
    state.update(shared=count, selected=len(selected), truth=str(truth.relative_to(root)),
                 inputs={k: str(v.relative_to(root)) for k, v in trajectories.items()},
                 before={k: str(v.relative_to(root)) for k, v in before.items()})
    print(tr('Selected {0} of {1} common timestamps').format(len(selected), count), flush=True)
    results = root / 'results'
    for name in LIO:
        archive = str(trajectories[name].parent)
        execute(parse_args([archive, '--backend', 'rtabmap', '--hba']), results / name, selected)
        execute(parse_args([archive, '--hba']), results / (name + '_direct'), selected)
    for name in NATIVE:
        opts = [str(args.bag), '--native', name, '--trajectory', str(trajectories[name]), '--hba']
        execute(parse_args(opts), results / name, selected)


def report(root):
    # Start a fresh process to keep the evaluation separate from the estimators.
    subprocess.run([sys.executable, str(Path(__file__).with_name('benchmark_report.py')), root], check=True)


def main():
    parser = argparse.ArgumentParser(
        prog='./navlab.sh', description=tr('Run five mapping routes and evaluate their common, exact scan timestamps.'))
    sub = parser.add_subparsers(dest='command', required=True)
    run = sub.add_parser('benchmark')
    run.add_argument('bag', type=Path)
    run.add_argument('--stride', type=int, default=10, help=tr('take every Nth common pose'))
    run.add_argument('--frames', type=int, default=0, help=tr('0 reads the full bag'))
    run.add_argument('--output', type=Path, default=Path('data/benchmarks'))
    sub.add_parser('report').add_argument('folder', type=Path)
    args = parser.parse_args()
    if args.command == 'report':
        report(args.folder.resolve())
        return
    if args.frames < 0 or args.stride < 1 or not (args.bag / 'metadata.yaml').is_file():
        parser.error(tr('Expected a Gazebo MCAP bag, nonnegative frame limit and positive stride'))
    bag_info = yaml.safe_load((args.bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {v['topic_metadata']['name']: v['message_count']
              for v in bag_info['topics_with_message_count']}
    if bag_info['storage_identifier'] != 'mcap' or not all(
            counts.get(topic) for topic in ('/lidar/points', '/lidar/imu', '/ground_truth/odom')):
        parser.error(tr('Expected MCAP snapshots, IMU and reference odometry'))
    available = counts['/lidar/points']
    count = min(args.frames or available, available)
    if count < 54 * args.stride + 1:
        parser.error(tr('Too few scans for 55 selected poses at this stride'))
    prepared_root()
    for target in ('rtab', 'hba', 'glim_native'):
        if not (Path('build/navlab_offline') / target).is_file():
            parser.error(tr('Run ./navlab.sh prepare-backend {0} first').format(target))
    root = args.output.resolve() / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True)
    print(root, flush=True)
    state = dict(status='running', bag=str(args.bag), frames=count, stride=args.stride)
    manifest = root / 'benchmark.json'
    manifest.write_text(json.dumps(state, indent=2))
    try:
        run_batch(args, root, state)
        state['status'] = 'complete'
    except BaseException as error:
        state.update(status='cancelled' if isinstance(error, KeyboardInterrupt) else 'failed',
                     error=str(error))
        raise
    finally:
        manifest.write_text(json.dumps(state, indent=2) + '\n')
    report(root)


if __name__ == '__main__':
    main()
