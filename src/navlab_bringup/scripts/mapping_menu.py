"""Workspace menu and map commands. Inspect data before starting ROS."""
import argparse
from datetime import datetime
import json
import math
import os
import re
from pathlib import Path
import shlex
import sys

from mapping import (BACKENDS, FUSION, LIO, NATIVE, SRC, backends, can_refine, default_stride, parse, plan,
                     reusable, summary)
from navlab_mapping.i18n import tr
from navlab_mapping.catalog import check, export_map, metadata, resolve_map, runs, versions


class Back(Exception):
    pass


def ask(prompt):
    answer = input(prompt + ' > ').strip()
    if answer.lower() == 'q':
        raise SystemExit
    if answer.lower() == 'b':
        raise Back
    return answer


def choose(label, options, home=False):
    if len(options) == 1:
        print(f'{label} · {options[0]}')
        return options[0]
    print(label)
    for index, name in enumerate(options, 1):
        print(f'  {index}. {name}')
    while True:
        if home:
            print(tr('  6. Navigation (planned)\n  0. Exit'))
        answer = ask(tr('Number [1], ') + ('' if home else tr('b for main menu, ')) + tr('q to quit')) or '1'
        if home and answer == '0':
            raise SystemExit
        if home and answer == '6':
            print(tr('This feature is not available yet'))
            raise Back
        if answer in map(str, range(1, len(options) + 1)):
            return options[int(answer) - 1]
        print(tr('Enter a number from 1 to {0}').format(len(options)))


def launch(*args):
    cmd = ['./navlab.sh', *args]
    print(shlex.join(cmd), flush=True)
    os.execv(cmd[0], cmd)


def bag():
    # Keep external symlinked recordings, but hide aliases of a listed bag.
    directories = {p.parent for p in Path('bags').glob('*/metadata.yaml')
                   if any(p.parent.glob('*.mcap'))}
    targets = {p.resolve() for p in directories if not p.is_symlink()}
    bags = sorted(str(p) for p in directories if not p.is_symlink() or p.resolve() not in targets)
    if not bags:
        raise ValueError(tr('No MCAP bag directories found under bags/'))
    bags.sort(key=lambda name: not name.endswith('_noisy'))
    return choose(tr('Bag'), bags)


def number(label, default, kind=int):
    while True:
        try:
            value = kind(ask(f'{label} [{default}]') or default)
            if 0 <= value < float('inf') and (kind is int or value > 0):
                return value
        except ValueError:
            pass
        print(tr('Enter a valid number'))


def toggle(label, default):
    while True:
        state = tr('On') if default else tr('Off')
        value = ask(tr('{0} [Enter to keep {1}, y to enable, n to disable]').format(label, state)).lower()
        if value in ('', 'y', 'n'):
            return value == 'y' if value else default


def mapping():
    tasks = [tr('Offline mapping · rosbag'), tr('Real-time mapping · playback or Gazebo'),
             tr('Reuse a frontend archive · optimize or fuse')]
    task = choose(tr('Mapping'), tasks)
    live = task == tasks[1]
    archive = task == tasks[2]
    sources = [tr('Replay a rosbag'), tr('Follow waypoints in Gazebo')]
    sim = live and choose(tr('Live data source'), sources) == sources[1]
    if archive:
        available = [(p, m) for p, m in runs() if reusable(p, m)]
        if not available:
            raise ValueError(tr('No reusable LIO archives. Map a route with a positive archive stride first'))
        folder, info = pick(available)
        frontend = info['frontend']
        args = ['--archive', str(folder)]
    else:
        args = ['--sim'] if sim else ['--bag', bag()]
        if live:
            args += ['--mode', 'realtime']
        frontend = choose(tr('Frontend'), [*LIO, *NATIVE])
        args += ['--frontend', frontend]
    if live:
        print(tr('Real-time mode runs the frontend only. You can optimize saved LIO archives offline.'))
    else:
        choices = {BACKENDS[k]: k for k in backends(frontend)}
        backend = choices[choose(tr('Backend'), list(choices))]
        args += ['--backend', backend]
        if archive and backend == 'none':
            modes = {'HBA': 'hba'}
            if info['archive_stride'] == 1 and info.get('frames') == ['odom', 'base_link']:
                modes.update({v: k for k, v in FUSION.items() if k != 'first'})
            else:
                print(tr('Multi-frame fusion requires odom → base_link clouds for every frame.'))
            mode = modes[choose(tr('Archive processing'), list(modes))]
            args += ['--refine' if mode == 'hba' else '--fusion', mode]
        elif can_refine(frontend, backend):
            if choose(tr('Map refinement'), [tr('No refinement'), 'HBA']) == 'HBA':
                args += ['--refine', 'hba']
            elif backend == 'none':
                modes = {v: k for k, v in FUSION.items()}
                args += ['--fusion', modes[choose(tr('Point cloud fusion'), list(modes))]]
    base = args.copy()
    if live:
        args.append('--rviz')
    actions = [tr('Start'), tr('Edit advanced settings'), tr('Back to main menu')]
    while True:
        try:
            preview = plan(parse(args))
            print(tr('\nMapping configuration\n') + summary(preview))
            if archive and preview.fusion == 'first':
                print(tr('Archive stride: {0}. The new stride must be a multiple of this value').format(info['archive_stride']))
            action = choose(tr('Confirm settings'), actions)
        except ValueError as error:
            print(error)
            action = choose(tr('Adjust settings'), actions[1:])
        if action == actions[0]:
            launch('mapping', *args)
        if action == actions[2]:
            return
        defaults = parse(args)
        voxel = defaults.voxel or (info['map_voxel'] if archive else 0.05)
        extra = ['--voxel', str(number(tr('Voxel size (m)'), voxel, float))]
        if defaults.fusion == 'first':
            stride = defaults.stride
            if stride is None:
                stride = info['archive_stride'] if archive else default_stride(frontend, defaults.backend)
            extra += ['--stride', str(number(tr('Archive/sample stride (0 disables archiving)'), stride))]
        if not archive:
            extra += ['--frames', str(number(tr('Input frames (0 for unlimited)'), defaults.frames))]
        if toggle('RViz', defaults.rviz):
            extra.append('--rviz')
        if not sim and not toggle(tr('Evaluate if ground truth is available'), not defaults.no_eval):
            extra.append('--no-eval')
        args = base + extra


def simulation():
    options = [tr('Start Gazebo · wait at rest'), tr('Start recording'), tr('Start waypoint following'),
               tr('Check bag timestamps'), tr('Record automatically from a preset')]
    print(tr('Choose 5 to record in one terminal. For manual recording, '
             'run 1, 2 and 3 in separate terminals in that order. When the route ends, '
             'stop recording before closing the simulation.'))
    task = choose(tr('Simulation and data collection'), options)
    if task == options[0]:
        profile = choose('IMU', ['noisy', 'ideal'])
        launch('simulation', f'imu_profile:={profile}')
    elif task == options[1]:
        name = ask(tr('New bag name'))
        if not re.fullmatch(r'\w[\w-]*', name) or (Path('bags') / name).exists():
            raise ValueError(tr('Choose an unused name with letters, digits, underscores or hyphens'))
        launch('record', name)
    elif task == options[2]:
        launch('follow')
    elif task == options[3]:
        launch('check-bag', bag())
    else:
        sys.path.insert(0, str(SRC.parent/'experiments/forward_lidar'))
        from presets import PRESETS
        labels = {f'{key} · {p.label()}': key for key, p in PRESETS.items()}
        key = labels[choose(tr('Recording preset · noisy IMU'), list(labels))]
        print(tr('{0} · Name conflicts create a new bag. Short bags take about 2 GiB, full bags 6–8 GiB.').format(PRESETS[key].name))
        if toggle(tr('Start simulation, record, follow waypoints and verify the bag'), False):
            launch('record-preset', key)


def experiments():
    tasks = [tr('Benchmark five pipelines'), tr('Regenerate a report from an existing batch')]
    if choose(tr('Benchmarks and evaluation'), tasks) == tasks[0]:
        selected = bag()
        stride = number(tr('Shared frame stride'), 10)
        frames = number(tr('Input frames (0 for unlimited)'), 0)
        if toggle(tr('Run all five pipelines'), False):
            launch('benchmark', selected, '--stride', str(stride), '--frames', str(frames))
    else:
        batches = []
        for path in Path('data').rglob('benchmark.json'):
            try:
                if json.loads(path.read_text()).get('status') == 'complete':
                    batches.append(str(path.parent))
            except (ValueError, OSError):
                continue
        if not batches:
            raise ValueError(tr('No completed batches'))
        launch('report', choose(tr('Completed batches'), sorted(batches, reverse=True)))


def manage():
    choices = [tr('Mapping runs · view or export'), tr('Map library · browse or verify versions')]
    browse(choose(tr('Map management'), choices) == choices[1])


def localize():
    import yaml
    items = entries(True)
    if not items:
        raise ValueError(tr('Export a 3D localization map from Map management first'))
    modes = [tr('Online localization · subscribe to a running frontend'), tr('Offline replay · separate frontend archive')]
    online = choose(tr('Localization with a prior map'), modes) == modes[0]
    print(tr('Select a prior map version'))
    folder, _ = pick(items)
    info = check(folder)
    ref = info['id']
    config = SRC / 'navlab_localization/config/registration.yaml'
    methods = [key for key in yaml.safe_load(config.read_text()) if key != 'common']
    origins = [tr('3D-BBS · automatic global search'), tr('Same origin and orientation · identity transform')]
    if online:
        print(tr('Run a frontend in the same ROS domain to publish /lio/odom and /lio/cloud_body.'))
        method = choose(tr('Localization method'), methods)
        origin = choose(tr('Initial correction'), origins + [tr('Enter map → odom manually')])
        args = ['localize', '--ros-args', '-p', f'map_id:={ref}', '-p', f'method:={method}']
        if origin == origins[0]:
            launch(*args)
            return
        pose = [0., 0., 0., 0., 0., 0., 1.]
        if origin != origins[1]:
            pose = list(map(float, ask(tr('x y z qx qy qz qw (meters, space-separated)')).split()))
            if (len(pose) != 7 or not all(map(math.isfinite, pose))
                    or abs(math.hypot(*pose[3:]) - 1) > 1e-4):
                raise ValueError(tr('Enter 7 finite values with a unit quaternion'))
        launch(*args, '-p', 'initial_map_odom:=' + json.dumps(pose))
        return

    if not info['source'].get('bag') or not (Path(info['source_run']) / 'ground_truth.tum').is_file():
        raise ValueError(tr('Offline scoring requires ground_truth.tum from the mapping run. '
                            'Online localization works without ground truth'))
    source_bag = Path(info['source'].get('bag') or '').resolve()
    archives = [(p, m) for p, m in runs()
                if m.get('bag') and Path(m['bag']).resolve() != source_bag
                and m.get('archive_stride', 0) > 0 and m.get('frames') == ['odom', 'base_link']
                and (p / 'clouds').is_dir() and (p / 'frontend.tum').is_file()
                and (p / 'ground_truth.tum').is_file() and 'backend' not in m]
    if not archives:
        raise ValueError(tr('No separate frontend archive with ground truth and individual scans found'))
    print(tr('Select a separate frontend archive'))
    query, meta = pick(archives)
    method = choose(tr('Localization method'), [tr('All')] + methods)
    init = '3d_bbs' if choose(tr('Initial correction'), origins) == origins[0] else 'identity'
    stride = meta['archive_stride']
    output = Path('data/localization') / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    print(tr('Replay results · {0}').format(output))
    launch('localize', '--replay', ref, str(query), str(output), '--init', init,
           '--stride', str(10 if 10 % stride == 0 else stride),
           '--methods', *(methods if method == tr('All') else [method]))


def describe(folder, meta):
    src = meta.get('source') if 'schema' in meta else meta
    route = src['frontend']
    backend = src.get('backend', 'none')
    if backend not in ('none', route):
        route += ' + ' + backend
    if backend == route and backend in BACKENDS:
        route = BACKENDS[backend]
    if 'native_pipeline' in src:
        route += tr(' · native odometry')
    if src.get('hba'):
        route += ' + HBA'
    if 'fusion' in src:
        method = src['fusion']['method']
        route += f" · {FUSION.get(method, method)} [{method}]"
    bag = Path(src.get('bag') or 'Gazebo').name
    status = '' if src['status'] == 'complete' else ' · ' + src['status']
    title = f"{meta['id']} · {bag}" if 'id' in meta else bag
    return tr('{0} · {1} · {2:,} frames · {3:,} points · {4:g} cm{5}\n     {6}').format(
        title, route, src['paired'], src['points'], src['map_voxel'] * 100, status, folder)


def entries(library):
    if not library:
        return runs()
    items = []
    for name in sorted(Path('maps').glob('*')):
        for folder in versions(name):
            try:
                items.append((folder, metadata(folder)))
            except (OSError, ValueError) as error:
                print(tr('Skipping invalid manifest · {0} · {1}').format(folder, error), file=sys.stderr)
    return items


def matches(query, text):
    return all(term in text.casefold() for term in query.casefold().split())


def pick(items):
    query, start = '', 0
    while True:
        rows = [(p, m) for p, m in items if matches(query, describe(p, m))]
        page = rows[start:start+8]
        print(tr('\n{0} entries · Filter: {1}').format(len(rows), query or tr('All')))
        for i, (folder, info) in enumerate(page, start+1):
            print(f'{i:3}. {describe(folder, info)}')
        answer = ask(tr('Number, /keyword to filter, / to clear, n/p for next/previous page, b for main menu, q to quit'))
        if answer.startswith('/'):
            query, start = answer[1:].strip(), 0
        elif answer == 'n' and start+8 < len(rows):
            start += 8
        elif answer == 'p' and start:
            start -= 8
        elif answer in map(str, range(start+1, start+len(page)+1)):
            return rows[int(answer)-1]
        else:
            print(tr('Enter a number on this page or a valid command'))


def browse(library):
    items = entries(library)
    if not items:
        print(tr('Map library is empty. Export a mapping run first.') if library else tr('No results available under data/.'))
        return
    folder, info = pick(items)
    print(describe(folder, info))
    if library:
        details(folder, info)
        if choose(tr('Map library'), [tr('View in RViz'), tr('Verify files')]) == tr('Verify files'):
            verify(folder)
            return
        check(folder)
    elif choose(tr('Mapping runs'), [tr('View in RViz'), tr('Export as a localization map')]) == tr('Export as a localization map'):
        partial = info['status'] != 'complete'
        if partial and ask(tr('Partial route. Type yes to continue')) != 'yes':
            return
        publish(folder, ask(tr('Map name (existing names get a new version)')), partial)
        return
    launch('view', str(folder))


def publish(run, name, partial):
    folder = export_map(run, name, allow_partial=partial)
    print(tr('Exported · {0}/map.pcd').format(folder))
    print(tr('View · ./navlab.sh maps view {0}').format(folder.relative_to('maps')))


def details(folder, info):
    print(tr('Exported · {0}').format(info['created_utc']))
    print(tr('Source · {0} · {1}').format(info['source_run'], info['source'].get('bag') or 'Gazebo'))
    print(tr('Frame · {0} → map (same origin and axes)').format(info['source_frame']))
    print(tr('Bounds · ') + '  '.join(f'{axis} [{lo:.2f}, {hi:.2f}] m'
                             for axis, lo, hi in zip('XYZ', *info['bounds_m'])))
    print(tr('Files · {0}/map.pcd · {1} · run.json').format(folder, info['trajectory']))


def verify(folder):
    check(folder)
    print(tr('Verification passed · {0}').format(folder))


def command():
    parser = argparse.ArgumentParser(prog='./navlab.sh maps', description=tr('Manage 3D localization maps'))
    sub = parser.add_subparsers(dest='action')
    sub.add_parser('list', help=tr('List map versions (default)'))
    sub.add_parser('runs', help=tr('List runs by time')).add_argument('keywords', nargs='*')
    export = sub.add_parser('export', help=tr('Export a new version from a run directory'))
    export.add_argument('run', type=Path)
    export.add_argument('name', help=tr('Map name'))
    export.add_argument('--allow-partial', action='store_true', help=tr('Allow frame-limited runs or manually stopped simulations'))
    for action, help_text in [('info', tr('Show details')), ('check', tr('Verify files')), ('view', tr('Open in RViz'))]:
        sub.add_parser(action, help=help_text).add_argument('ref', help=tr('NAME (latest) or NAME/v001'))
    args = parser.parse_args()
    if args.action in (None, 'list', 'runs'):
        library = args.action != 'runs'
        query = '' if library else ' '.join(args.keywords)
        rows = [(p, m) for p, m in entries(library) if matches(query, describe(p, m))]
        for folder, info in rows:
            print(describe(folder, info))
        if not rows:
            print(tr('Map library is empty. Run ./navlab.sh maps export RUN NAME.') if library else tr('No matching mapping runs.'))
    elif args.action == 'export':
        publish(args.run, args.name, args.allow_partial)
    else:
        folder = resolve_map(args.ref)
        if args.action == 'view':
            check(folder)
            launch('view', str(folder))
        elif args.action == 'check':
            verify(folder)
        else:
            info = metadata(folder)
            print(describe(folder, info))
            details(folder, info)


ERRORS = (OSError, ValueError, KeyError, TypeError, ArithmeticError, ImportError)


def main():
    if sys.argv[1:]:
        if sys.argv[1] == '--latest-run':
            for folder, info in runs():
                if info['status'] == 'complete' and 'native_pipeline' not in info:
                    launch('view', str(folder))
            raise ValueError(tr('No completed mapping runs under data/'))
        return command()
    actions = {
        tr('Simulation and data collection'): simulation,
        tr('Mapping'): mapping,
        tr('Benchmarks and evaluation'): experiments,
        tr('Map management'): manage,
        tr('Localization with a prior map'): localize,
    }
    while True:
        try:
            task = choose('\nNavLab', list(actions), home=True)
            actions[task]()
        except Back:
            continue
        except ERRORS as error:
            print(tr('Operation failed · {0}').format(error), file=sys.stderr)


if __name__ == '__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print()
    except ERRORS as error:
        sys.exit(tr('Operation failed · {0}').format(error))
