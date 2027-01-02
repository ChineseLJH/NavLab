"""Plan one compatible mapping route. Only execution needs the ROS container."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import subprocess
import sys

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / name) for name in ('navlab_mapping', 'navlab_localization', 'navlab_evaluation')]
from navlab_localization.frontends import FRONTENDS
from navlab_mapping.i18n import tr
from navlab_mapping.catalog import metadata, partial_run


LIO = ('fastlio2', 'pointlio', 'dlio')
NATIVE = {'glim': 'glim', 'kiss_icp': 'kiss_slam'}
BACKENDS = {'none': tr('No backend'), 'rtabmap': 'RTAB-Map', 'glim': 'GLIM Global Mapping',
            'kiss_slam': 'KISS-SLAM'}
FUSION = {'first': tr('Keep first point (default)'), 'multiframe': tr('Multi-frame fusion'),
          'near20': tr('Multi-frame fusion + near-range filter (experimental, may remove stair treads and obstacles)')}


def backends(frontend, realtime=False):
    if realtime:
        return ['none']
    return ['none', 'rtabmap' if frontend in LIO else NATIVE[frontend]]


def can_refine(frontend, backend, realtime=False):
    return not realtime and (frontend in LIO or backend != 'none')


def reusable(folder, info):
    return (info.get('frontend') in LIO and 'backend' not in info and
            (info.get('status') == 'complete' or partial_run(info)) and
            info.get('archive_stride', 0) > 0 and info.get('received') == info.get('paired')
            and (folder / 'frontend.tum').is_file() and (folder / 'clouds').is_dir())


def parse(argv=None):
    parser = argparse.ArgumentParser(
        prog='./navlab.sh mapping',
        description=tr('Map a single route or reuse a frontend archive for optimization or fusion'))
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--bag', type=Path, help=tr('Bag name under bags/ or path to an MCAP directory'))
    source.add_argument('--archive', type=Path, help=tr('Reuse a frontend archive without rerunning odometry'))
    source.add_argument('--sim', action='store_true', help=tr('Follow waypoints live in Gazebo'))
    parser.add_argument('--mode', choices=['offline', 'realtime'], help=tr('Bag playback mode (default: offline)'))
    parser.add_argument('--frontend', choices=FRONTENDS, help=tr('Inferred from the archive when reusing one'))
    parser.add_argument('--backend', choices=BACKENDS, default='none')
    parser.add_argument('--refine', choices=['none', 'hba'], default='none')
    parser.add_argument('--fusion', choices=FUSION, default='first',
                        help=tr('Multi-frame fusion archives every frame and requires offline LIO '
                                'without a backend or HBA. near20 may remove stair treads and obstacles'))
    parser.add_argument('--stride', type=int,
                        help=tr('Archive or sample every N frames. Fusion requires 1. Defaults to 10 '
                                'when optimization is available. Set 0 to disable archiving'))
    parser.add_argument('--voxel', type=float, help=tr('Map voxel size in meters (default: 0.05 or the archived value)'))
    parser.add_argument('--frames', type=int, default=0, help=tr('Limit input frames (default: unlimited)'))
    parser.add_argument('--rviz', action='store_true', help=tr('Show live data or open the final offline map'))
    parser.add_argument('--no-eval', action='store_true', help=tr('Skip ground-truth evaluation'))
    parser.add_argument('--dry-run', action='store_true', help=tr('Validate inputs and preview the configuration without running'))
    return parser.parse_args(argv)


def default_stride(frontend, backend):
    return 10 if frontend in LIO or backend != 'none' else 0


def plan(a):
    old = {}
    if a.archive:
        old = metadata(a.archive)
        if not reusable(a.archive, old):
            raise ValueError(tr('Expected a complete LIO frontend archive with clouds/'))
        if a.frames or a.mode or (a.frontend and a.frontend != old['frontend']):
            raise ValueError(tr('Reusing an archive fixes the frontend, mode and input frames'))
        a.frontend = old['frontend']
        if a.backend == a.refine == 'none' and a.fusion == 'first':
            raise ValueError(tr('Choose a backend, HBA or multi-frame fusion when reusing an archive'))
    elif not a.frontend:
        raise ValueError(tr('Specify --frontend'))
    if a.sim and a.mode == 'offline':
        raise ValueError(tr('Gazebo requires real-time mode'))
    a.mode = 'archive' if a.archive else a.mode or ('realtime' if a.sim else 'offline')
    live = a.mode == 'realtime'
    options = backends(a.frontend, live)
    if a.backend not in options:
        raise ValueError(tr('Available backends for {0} / {1}: {2}').format(a.frontend, a.mode, ', '.join(options)))
    if a.refine == 'hba' and not can_refine(a.frontend, a.backend, live):
        raise ValueError(tr('HBA requires offline mode and a native backend for GLIM or KISS-ICP'))
    if a.voxel is None:
        a.voxel = old.get('map_voxel', 0.05)
    if a.stride is None:
        default = 1 if a.fusion != 'first' else default_stride(a.frontend, a.backend)
        a.stride = old.get('archive_stride', default)
    if a.fusion != 'first':
        if live or a.frontend not in LIO or a.backend != 'none' or a.refine != 'none':
            raise ValueError(tr('Multi-frame fusion requires offline LIO without a backend or HBA'))
        if a.stride != 1 or old.get('archive_stride', 1) != 1:
            raise ValueError(tr('Multi-frame fusion requires clouds for every frame. Remap the original bag with --stride 1'))
        if a.archive and old.get('frames') != ['odom', 'base_link']:
            raise ValueError(tr('Multi-frame fusion requires an odom → base_link archive'))
    if not 0 < a.voxel < math.inf or a.frames < 0 or a.stride < 0:
        raise ValueError(tr('Voxel size must be positive. Frame count and stride cannot be negative'))
    if (a.backend != 'none' or a.refine != 'none') and not a.stride:
        raise ValueError(tr('Backend optimization requires --stride greater than 0'))
    if a.archive and a.stride % old['archive_stride']:
        raise ValueError(tr('Sampling stride must be a multiple of the archive stride ({0})').format(old['archive_stride']))
    if a.bag:
        if len(a.bag.parts) == 1:
            a.bag = Path('bags') / a.bag
        manifest = a.bag / 'metadata.yaml'
        if not manifest.is_file() or not any(a.bag.glob('*.mcap')):
            raise ValueError(tr('MCAP bag not found · {0}').format(a.bag))
        import yaml
        try:
            bag = yaml.safe_load(manifest.read_text())['rosbag2_bagfile_information']
        except (yaml.YAMLError, KeyError, TypeError) as error:
            raise ValueError(tr('Cannot parse {0}').format(manifest)) from error
        counts = {r['topic_metadata']['name']: r['message_count'] for r in bag['topics_with_message_count']}
        if bag['storage_identifier'] != 'mcap' or not counts.get('/lidar/points'):
            raise ValueError(tr('Expected an MCAP bag with /lidar/points'))
        if FRONTENDS[a.frontend].use_imu and not counts.get('/lidar/imu'):
            raise ValueError(tr('{0} requires /lidar/imu').format(a.frontend))
        total = counts['/lidar/points']
        available = min(total, a.frames or total)
        a.no_eval |= not counts.get('/ground_truth/odom')
        a.partial = available < total
        a.dataset = a.bag.name
    elif a.archive:
        available = old['paired']
        truth = a.archive / 'ground_truth.tum'
        a.no_eval |= not truth.is_file() or not truth.stat().st_size
        a.partial = partial_run(old)
        a.dataset = Path(old.get('bag') or 'simulation').name
    else:
        a.dataset, a.no_eval, a.partial = 'simulation', True, bool(a.frames)
    if a.refine == 'hba' and (available - 1) // a.stride + 1 < 55:
        raise ValueError(tr('HBA requires at least 55 valid keyframes. Reduce the stride or provide more frames'))
    if a.dataset in ('', '.', '..'):
        raise ValueError(tr('Invalid dataset name'))
    return a


def summary(a):
    view = (tr('Live') if a.mode == 'realtime' else tr('Open when done')) if a.rviz else tr('Off')
    fusion = ''
    if a.fusion != 'first':
        note = tr('Reuse per-frame archive') if a.archive else tr('Archiving every frame uses additional disk space and memory')
        fusion = tr('Fusion    {0} · {1}\n').format(FUSION[a.fusion], note)
    elif not a.archive and a.mode == 'offline' and a.frontend in LIO and a.backend == a.refine == 'none':
        fusion = tr('Fusion    {0}\n').format(FUSION['first'])
    return tr('Input     {0} · {1}\n'
              'Frontend  {2}    Backend  {3}    Refinement  {4}\n'
              '{5}Voxel     {6:g} m    Archive/sample stride  {7}    Input frames  {8}\n'
              'RViz      {9}    Ground-truth evaluation  {10}').format(
        a.archive or a.bag or 'Gazebo', a.mode, a.frontend, BACKENDS[a.backend], a.refine,
        fusion, a.voxel, a.stride or tr('Off'), a.frames or tr('All'), view,
        tr('Off or no ground truth') if a.no_eval else tr('On'))


def write(path, info):
    path.write_text(json.dumps(info, ensure_ascii=False, indent=2) + '\n')


def preflight(a):
    if a.fusion == 'near20':
        try:
            from scipy.spatial import cKDTree  # noqa: F401
        except ImportError as error:
            raise ValueError(tr('Near-range filtering requires python3-scipy')) from error
    if a.backend == 'kiss_slam':
        from navlab_mapping.kiss_native import prepared_root
        prepared_root()
    targets = {'rtabmap': ['rtab'], 'glim': ['glim_native']}.get(a.backend, [])
    if a.refine == 'hba':
        targets.append('hba')
    for target in targets:
        if not os.access(Path('build/navlab_offline') / target, os.X_OK):
            raise ValueError(tr('First run ./navlab.sh prepare-backend {0}').format(target))


def collect(a, root):
    # The standalone launch appends a timestamp. Move only this run, before creating any links.
    dest = root / 'frontend'
    cmd = ['./navlab.sh', a.frontend, f'output:={root}', f'frames:={a.frames}',
           f'map_voxel:={a.voxel}', f'archive_stride:={a.stride}',
           'rviz:=' + str(a.rviz and a.mode == 'realtime').lower()]
    cmd += (['source:=sim', 'follow:=true', 'headless:=' + str(not a.rviz).lower()] if a.sim else
            ['source:=bag', f'bag:={a.bag}', f'mode:={a.mode}'])
    log = root / 'logs/frontend.log'
    print(tr('Running frontend · {0}').format(log), flush=True)
    with log.open('x') as stream, subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace') as result:
        try:
            for line in result.stdout:
                stream.write(line)
                if 'paired=' in line or 'Close RViz' in line or '[ERROR]' in line:
                    stream.flush()
                    print(line.strip(), flush=True)
        except KeyboardInterrupt:
            # The launch shares the foreground process group and is saving its final scan.
            result.wait()
            if not a.sim:
                raise
    records = list(root.glob('*/run.json'))
    if len(records) != 1:
        raise RuntimeError(tr('Expected exactly one frontend result. Check {0}').format(log))
    records[0].parent.rename(dest)
    info = metadata(dest)
    if (result.returncode or info['status'] != 'complete' and not partial_run(info)
            or info['received'] != info['paired'] or not (dest / 'map.pcd').is_file()):
        raise RuntimeError(tr('Frontend status: {0}. Check {1}').format(info['status'], log))
    if a.bag:
        stats = json.loads((dest / 'source.json').read_text())
        if (stats['sent'] != stats['confirmed'] or stats['sent'] != info['expected']
                or stats['sent'] != info['paired'] + info['initializing']):
            raise RuntimeError(tr('Frontend frame counts disagree. Check {0}').format(log))
    a.partial = partial_run(info)
    return dest


def native_frontend(a, backend):
    """Rebuild native odometry on the very same sampled scans as native SLAM."""
    from navlab_mapping.offline import read_tum, rebuild, save_tum, select
    before = 'glim/odom_lidar.txt' if a.backend == 'glim' else 'kiss_slam/before.tum'
    stamps = read_tum(backend / 'optimized.tum')[0]
    _, poses = select(read_tum(backend / before), stamps)
    front = backend.parent / 'frontend'
    front.mkdir()
    (front / 'pcd').symlink_to('../backend/pcd')
    save_tum(front / 'frontend.tum', stamps, poses)
    count = rebuild(front, poses, a.voxel, 'map.pcd')
    write(front / 'run.json', dict(status='limited' if a.partial else 'complete',
          frontend=a.frontend, native_pipeline=a.backend, bag=str(a.bag), points=count,
          map_voxel=a.voxel, paired=len(stamps), map_frame='odom', sample_stride=a.stride))
    return front


def execute(a):
    import yaml
    from navlab_mapping.offline import execute as optimize, parse_args
    preflight(a)
    root = Path('data/mapping') / a.dataset / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True)
    (root / 'logs').mkdir()
    config = {k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()}
    (root / 'config.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    stages = {}
    state = dict(status='running', stages=stages)
    manifest = root / 'run.json'
    write(manifest, state)
    print(tr('Run directory · {0}').format(root), flush=True)
    try:
        backend, hba = root / 'backend', root / 'hba'
        common = ['--voxel', str(a.voxel)]
        sampling = a.stride if a.archive else None
        if a.backend in NATIVE.values():
            args = parse_args([str(a.bag), '--native', a.backend, '--frames', str(a.frames),
                               '--stride', str(a.stride), *common])
            optimize(args, backend, partial=a.partial)
            front = native_frontend(a, backend)
        else:
            front = a.archive or collect(a, root)
        stages['frontend'] = str(front)
        write(manifest, state)
        if a.fusion != 'first':
            from navlab_mapping.fusion import fuse
            fuse(front, root / 'fusion', a.voxel, a.fusion)
            stages['fusion'] = str(root / 'fusion')
        if a.backend == 'rtabmap':
            args = parse_args([str(front), '--backend', 'rtabmap', *common])
            optimize(args, backend, sample_stride=sampling, partial=a.partial)
        if a.backend != 'none':
            stages['backend'] = str(backend)
            write(manifest, state)
        if a.refine == 'hba':
            seed = backend if 'backend' in stages else None
            args = parse_args([str(seed or front), '--hba', *common])
            optimize(args, hba, seed=seed, sample_stride=None if seed else sampling, partial=a.partial)
            stages['hba'] = str(hba)
        final = next(reversed(stages.values()))
        state.update(final=final, evaluation='disabled' if a.no_eval else 'pending')
        write(manifest, state)
        if not a.no_eval:
            from mapping_evaluation import evaluate
            state['evaluation'] = evaluate(a, root, front)
        state['status'] = 'limited' if a.partial else 'complete'
    except BaseException as error:
        state.update(status='cancelled' if isinstance(error, KeyboardInterrupt) else 'failed',
                     error=str(error))
        raise
    finally:
        write(manifest, state)
    print(tr('Stages available to view or export'))
    for stage, folder in stages.items():
        print(f'  {stage} · {folder}')
    if state['evaluation'] == 'evaluation/metrics.csv':
        print(tr('Evaluation · {0}/evaluation/metrics.csv').format(root))
    print(tr('View final stage · ./navlab.sh view {0}\nExport a stage · ./navlab.sh maps export RUN NAME').format(final)
          + (' --allow-partial' if a.partial else ''), flush=True)
    if a.rviz and a.mode != 'realtime':
        subprocess.run(['./navlab.sh', 'view', final], check=True)


if __name__ == '__main__':
    try:
        options = plan(parse())
        print(summary(options), flush=True)
        if not options.dry_run:
            execute(options)
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, KeyError, OSError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(tr('Mapping failed · {0}').format(error))
