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
            print('  6. 导航（待开发）\n  0. 退出')
        answer = ask('编号 [1]，' + ('' if home else 'b 返回主页，') + 'q 退出') or '1'
        if home and answer == '0':
            raise SystemExit
        if home and answer == '6':
            print('该功能尚未接入')
            raise Back
        if answer in map(str, range(1, len(options) + 1)):
            return options[int(answer) - 1]
        print(f'请输入 1–{len(options)}')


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
        raise ValueError('bags/ 下没有找到 MCAP 数据包目录')
    bags.sort(key=lambda name: not name.endswith('_noisy'))
    return choose('数据包', bags)


def number(label, default, kind=int):
    while True:
        try:
            value = kind(ask(f'{label} [{default}]') or default)
            if 0 <= value < float('inf') and (kind is int or value > 0):
                return value
        except ValueError:
            pass
        print('请输入有效数值')


def toggle(label, default):
    while True:
        value = ask(f'{label} [回车保持{"开启" if default else "关闭"}，y 开启，n 关闭]').lower()
        if value in ('', 'y', 'n'):
            return value == 'y' if value else default


def mapping():
    tasks = ['离线建图 · rosbag', '实时建图 · 回放或 Gazebo', '复用前端归档 · 优化或融合']
    task = choose('建图', tasks)
    live = task == tasks[1]
    archive = task == tasks[2]
    sim = live and choose('实时数据源', ['rosbag 回放', 'Gazebo 巡航']) == 'Gazebo 巡航'
    if archive:
        available = [(p, m) for p, m in runs() if reusable(p, m)]
        if not available:
            raise ValueError('没有可复用的 LIO 归档，请先建图并将归档间隔设为正数')
        folder, info = pick(available)
        frontend = info['frontend']
        args = ['--archive', str(folder)]
    else:
        args = ['--sim'] if sim else ['--bag', bag()]
        if live:
            args += ['--mode', 'realtime']
        frontend = choose('前端', [*LIO, *NATIVE])
        args += ['--frontend', frontend]
    if live:
        print('实时模式只运行前端。可对保存的 LIO 归档离线优化。')
    else:
        choices = {BACKENDS[k]: k for k in backends(frontend)}
        backend = choices[choose('后端', list(choices))]
        args += ['--backend', backend]
        if archive and backend == 'none':
            modes = {'HBA': 'hba'}
            if info['archive_stride'] == 1 and info.get('frames') == ['odom', 'base_link']:
                modes.update({v: k for k, v in FUSION.items() if k != 'first'})
            else:
                print('多帧融合需要逐帧归档的 odom → base_link 点云。')
            mode = modes[choose('归档处理', list(modes))]
            args += ['--refine' if mode == 'hba' else '--fusion', mode]
        elif can_refine(frontend, backend):
            if choose('地图精化', ['不精化', 'HBA']) == 'HBA':
                args += ['--refine', 'hba']
            elif backend == 'none':
                modes = {v: k for k, v in FUSION.items()}
                args += ['--fusion', modes[choose('点云融合', list(modes))]]
    base = args.copy()
    if live:
        args.append('--rviz')
    actions = ['开始运行', '修改高级参数', '返回主页']
    while True:
        try:
            preview = plan(parse(args))
            print('\n建图配置\n' + summary(preview))
            if archive and preview.fusion == 'first':
                print(f"原归档间隔  {info['archive_stride']}，新间隔须为该值的整数倍")
            action = choose('确认配置', actions)
        except ValueError as error:
            print(error)
            action = choose('调整配置', actions[1:])
        if action == actions[0]:
            launch('mapping', *args)
        if action == actions[2]:
            return
        defaults = parse(args)
        voxel = defaults.voxel or (info['map_voxel'] if archive else 0.05)
        extra = ['--voxel', str(number('体素边长（米）', voxel, float))]
        if defaults.fusion == 'first':
            stride = defaults.stride
            if stride is None:
                stride = info['archive_stride'] if archive else default_stride(frontend, defaults.backend)
            extra += ['--stride', str(number('归档/采样间隔（0 关闭）', stride))]
        if not archive:
            extra += ['--frames', str(number('输入帧数（0 不限）', defaults.frames))]
        if toggle('RViz', defaults.rviz):
            extra.append('--rviz')
        if not sim and not toggle('有真值时评估', not defaults.no_eval):
            extra.append('--no-eval')
        args = base + extra


def simulation():
    options = ['启动 Gazebo · 静止等待', '开始录包', '启动航点巡航', '检查录包时间戳', '按预设自动录包']
    print('单终端自动录包选 5。手动采集用三个终端依次运行 1、2、3。巡航结束后先停止录包，再关闭仿真。')
    task = choose('仿真与数据采集', options)
    if task == options[0]:
        profile = choose('IMU', ['noisy', 'ideal'])
        launch('simulation', f'imu_profile:={profile}')
    elif task == options[1]:
        name = ask('新数据包名称')
        if not re.fullmatch(r'\w[\w-]*', name) or (Path('bags') / name).exists():
            raise ValueError('请使用未占用的名称，只用文字、数字、下划线或短横线')
        launch('record', name)
    elif task == options[2]:
        launch('follow')
    elif task == options[3]:
        launch('check-bag', bag())
    else:
        sys.path.insert(0, str(SRC.parent/'experiments/forward_lidar'))
        from presets import PRESETS
        labels = {f'{key} · {p.label()}': key for key, p in PRESETS.items()}
        key = labels[choose('录包预设 · 带噪声 IMU', list(labels))]
        print(f'{PRESETS[key].name} · 同名另存。短包约 2 GiB，完整包约 6–8 GiB。')
        if toggle('自动启动仿真、录制、巡航并核验', False):
            launch('record-preset', key)


def experiments():
    tasks = ['五路线批量评估', '从已有批次重新生成报告']
    if choose('批量实验与评估', tasks) == tasks[0]:
        selected = bag()
        stride = number('共同帧间隔', 10)
        frames = number('输入帧数（0 不限）', 0)
        if toggle('开始运行五条路线', False):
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
            raise ValueError('没有已完成的批次')
        launch('report', choose('已完成批次', sorted(batches, reverse=True)))


def manage():
    choices = ['建图结果 · 查看或导出', '地图库 · 查看版本或校验']
    browse(choose('地图管理', choices) == choices[1])


def localize():
    import yaml
    items = entries(True)
    if not items:
        raise ValueError('请先从地图管理导出三维定位地图')
    modes = ['在线定位 · 订阅已有前端', '离线复测 · 独立前端归档']
    online = choose('先验地图定位', modes) == modes[0]
    print('选择先验地图版本')
    folder, _ = pick(items)
    info = check(folder)
    ref = info['id']
    config = SRC / 'navlab_localization/config/registration.yaml'
    methods = [key for key in yaml.safe_load(config.read_text()) if key != 'common']
    origins = ['3D-BBS · 自动全图搜索', '原点和朝向一致 · 单位变换']
    if online:
        print('请在同一 ROS 域运行前端，提供 /lio/odom 和 /lio/cloud_body。')
        method = choose('定位算法', methods)
        origin = choose('初始修正', origins + ['手动输入 map → odom'])
        args = ['localize', '--ros-args', '-p', f'map_id:={ref}', '-p', f'method:={method}']
        if origin == origins[0]:
            launch(*args)
            return
        pose = [0., 0., 0., 0., 0., 0., 1.]
        if origin != origins[1]:
            pose = list(map(float, ask('x y z qx qy qz qw（米，空格分隔）').split()))
            if (len(pose) != 7 or not all(map(math.isfinite, pose))
                    or abs(math.hypot(*pose[3:]) - 1) > 1e-4):
                raise ValueError('请输入 7 个有限数，四元数模长应为 1')
        launch(*args, '-p', 'initial_map_odom:=' + json.dumps(pose))
        return

    if not info['source'].get('bag') or not (Path(info['source_run']) / 'ground_truth.tum').is_file():
        raise ValueError('离线评分需要建图来源的 ground_truth.tum，在线定位不需要真值')
    source_bag = Path(info['source'].get('bag') or '').resolve()
    archives = [(p, m) for p, m in runs()
                if m.get('bag') and Path(m['bag']).resolve() != source_bag
                and m.get('archive_stride', 0) > 0 and m.get('frames') == ['odom', 'base_link']
                and (p / 'clouds').is_dir() and (p / 'frontend.tum').is_file()
                and (p / 'ground_truth.tum').is_file() and 'backend' not in m]
    if not archives:
        raise ValueError('未找到带真值和单帧点云的独立前端归档')
    print('选择独立前端归档')
    query, meta = pick(archives)
    method = choose('定位算法', ['全部'] + methods)
    init = '3d_bbs' if choose('初始修正', origins) == origins[0] else 'identity'
    stride = meta['archive_stride']
    output = Path('data/localization') / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    print(f'复测结果 · {output}')
    launch('localize', '--replay', ref, str(query), str(output), '--init', init,
           '--stride', str(10 if 10 % stride == 0 else stride),
           '--methods', *(methods if method == '全部' else [method]))


def describe(folder, meta):
    src = meta.get('source') if 'schema' in meta else meta
    route = src['frontend']
    backend = src.get('backend', 'none')
    if backend not in ('none', route):
        route += ' + ' + backend
    if backend == route and backend in BACKENDS:
        route = BACKENDS[backend]
    if 'native_pipeline' in src:
        route += ' · 原生里程计'
    if src.get('hba'):
        route += ' + HBA'
    if 'fusion' in src:
        method = src['fusion']['method']
        route += f" · {FUSION.get(method, method)} [{method}]"
    bag = Path(src.get('bag') or 'Gazebo').name
    status = '' if src['status'] == 'complete' else ' · ' + src['status']
    title = f"{meta['id']} · {bag}" if 'id' in meta else bag
    return (f"{title} · {route} · {src['paired']:,} 帧 · "
            f"{src['points']:,} 点 · {src['map_voxel']*100:g} cm{status}\n     {folder}")


def entries(library):
    if not library:
        return runs()
    items = []
    for name in sorted(Path('maps').glob('*')):
        for folder in versions(name):
            try:
                items.append((folder, metadata(folder)))
            except (OSError, ValueError) as error:
                print(f'跳过损坏的清单 · {folder} · {error}', file=sys.stderr)
    return items


def matches(query, text):
    return all(term in text.casefold() for term in query.casefold().split())


def pick(items):
    query, start = '', 0
    while True:
        rows = [(p, m) for p, m in items if matches(query, describe(p, m))]
        page = rows[start:start+8]
        print(f'\n共 {len(rows)} 项 · 筛选条件  {query or "全部"}')
        for i, (folder, info) in enumerate(page, start+1):
            print(f'{i:3}. {describe(folder, info)}')
        answer = ask('编号，/关键词 筛选，/ 清空，n/p 翻页，b 返回主页，q 退出')
        if answer.startswith('/'):
            query, start = answer[1:].strip(), 0
        elif answer == 'n' and start+8 < len(rows):
            start += 8
        elif answer == 'p' and start:
            start -= 8
        elif answer in map(str, range(start+1, start+len(page)+1)):
            return rows[int(answer)-1]
        else:
            print('请输入当前页的编号或有效操作')


def browse(library):
    items = entries(library)
    if not items:
        print('地图库为空，请从建图结果导出。' if library else 'data/ 下没有可用结果。')
        return
    folder, info = pick(items)
    print(describe(folder, info))
    if library:
        details(folder, info)
        if choose('地图库', ['RViz 查看', '校验文件']) == '校验文件':
            verify(folder)
            return
        check(folder)
    elif choose('建图结果', ['RViz 查看', '导出为定位地图']) == '导出为定位地图':
        partial = info['status'] != 'complete'
        if partial and ask('仅有部分路程，输入 yes 继续') != 'yes':
            return
        publish(folder, ask('地图名称（同名自动新增版本）'), partial)
        return
    launch('view', str(folder))


def publish(run, name, partial):
    folder = export_map(run, name, allow_partial=partial)
    print(f'已导出 · {folder}/map.pcd')
    print(f'查看 · ./navlab.sh maps view {folder.relative_to("maps")}')


def details(folder, info):
    print(f"导出 · {info['created_utc']}")
    print(f"来源 · {info['source_run']} · {info['source'].get('bag') or 'Gazebo'}")
    print(f"坐标 · {info['source_frame']} → map（原点和轴向不变）")
    print('范围 · ' + '  '.join(f'{axis} [{lo:.2f}, {hi:.2f}] m'
                             for axis, lo, hi in zip('XYZ', *info['bounds_m'])))
    print(f"文件 · {folder}/map.pcd · {info['trajectory']} · run.json")


def verify(folder):
    check(folder)
    print(f'校验通过 · {folder}')


def command():
    parser = argparse.ArgumentParser(prog='./navlab.sh maps', description='管理三维定位地图')
    sub = parser.add_subparsers(dest='action')
    sub.add_parser('list', help='列出地图版本（默认）')
    sub.add_parser('runs', help='按时间列出实验结果').add_argument('keywords', nargs='*')
    export = sub.add_parser('export', help='从实验目录导出新版本')
    export.add_argument('run', type=Path)
    export.add_argument('name', help='地图名称')
    export.add_argument('--allow-partial', action='store_true', help='允许限帧实验或手动停止的仿真')
    for action, help_text in [('info', '查看详情'), ('check', '校验文件'), ('view', '用 RViz 打开')]:
        sub.add_parser(action, help=help_text).add_argument('ref', help='名称（最新版）或 名称/v001')
    args = parser.parse_args()
    if args.action in (None, 'list', 'runs'):
        library = args.action != 'runs'
        query = '' if library else ' '.join(args.keywords)
        rows = [(p, m) for p, m in entries(library) if matches(query, describe(p, m))]
        for folder, info in rows:
            print(describe(folder, info))
        if not rows:
            print('地图库为空，使用 ./navlab.sh maps export RUN NAME 导出。' if library else '没有匹配的建图结果。')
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
            raise ValueError('data/ 下没有已完成的建图结果')
        return command()
    actions = {'仿真与数据采集': simulation, '建图': mapping,
               '批量实验与评估': experiments, '地图管理': manage, '先验地图定位': localize}
    while True:
        try:
            task = choose('\nNavLab', list(actions), home=True)
            actions[task]()
        except Back:
            continue
        except ERRORS as error:
            print(f'操作失败 · {error}', file=sys.stderr)


if __name__ == '__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print()
    except ERRORS as error:
        sys.exit(f'操作失败 · {error}')
