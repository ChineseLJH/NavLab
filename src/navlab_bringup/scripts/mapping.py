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
from navlab_mapping.catalog import metadata, partial_run


LIO = ('fastlio2', 'pointlio', 'dlio')
NATIVE = {'glim': 'glim', 'kiss_icp': 'kiss_slam'}
BACKENDS = {'none': '无后端', 'rtabmap': 'RTAB-Map', 'glim': 'GLIM Global Mapping',
            'kiss_slam': 'KISS-SLAM'}
FUSION = {'first': '首点保留（默认）', 'multiframe': '多帧融合',
          'near20': '多帧融合＋近距过滤（实验，可能误删踏面和障碍）',
          'near20_keep': '近距过滤＋孤立空格保点（实验）'}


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
    parser = argparse.ArgumentParser(prog='./navlab.sh mapping', description='单路线建图，或复用前端归档进行优化或融合')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--bag', type=Path, help='bags/ 下的名称或 MCAP 目录')
    source.add_argument('--archive', type=Path, help='已有前端归档目录，不重新运行里程计')
    source.add_argument('--sim', action='store_true', help='Gazebo 实时巡航')
    parser.add_argument('--mode', choices=['offline', 'realtime'], help='读包方式，默认离线')
    parser.add_argument('--frontend', choices=FRONTENDS, help='复用归档时自动读取')
    parser.add_argument('--backend', choices=BACKENDS, default='none')
    parser.add_argument('--refine', choices=['none', 'hba'], default='none')
    parser.add_argument('--fusion', choices=FUSION, default='first',
                        help='离线 LIO 无后端、无 HBA 时可选多帧融合，自动逐帧归档。near20 和 near20_keep 可能误删踏面和障碍')
    parser.add_argument('--stride', type=int, help='每 N 帧归档或采样。多帧融合固定 1，支持优化时默认 10，0 关闭归档')
    parser.add_argument('--voxel', type=float, help='地图体素边长（米），默认 0.05 或沿用归档')
    parser.add_argument('--frames', type=int, default=0, help='限制输入帧数，默认不限')
    parser.add_argument('--rviz', action='store_true', help='实时显示或离线完成后查看最终地图')
    parser.add_argument('--no-eval', action='store_true', help='跳过真值评估')
    parser.add_argument('--dry-run', action='store_true', help='仅检查路线及输入并预览配置')
    return parser.parse_args(argv)


def default_stride(frontend, backend):
    return 10 if frontend in LIO or backend != 'none' else 0


def plan(a):
    old = {}
    if a.archive:
        old = metadata(a.archive)
        if not reusable(a.archive, old):
            raise ValueError('需要含 clouds/ 的完整 LIO 前端归档')
        if a.frames or a.mode or (a.frontend and a.frontend != old['frontend']):
            raise ValueError('复用归档沿用已有前端和输入帧，不能更改前端、模式或限制帧数')
        a.frontend = old['frontend']
        if a.backend == a.refine == 'none' and a.fusion == 'first':
            raise ValueError('复用归档请选择后端、HBA 或多帧融合')
    elif not a.frontend:
        raise ValueError('请指定 --frontend')
    if a.sim and a.mode == 'offline':
        raise ValueError('Gazebo 仅支持实时模式')
    a.mode = 'archive' if a.archive else a.mode or ('realtime' if a.sim else 'offline')
    live = a.mode == 'realtime'
    options = backends(a.frontend, live)
    if a.backend not in options:
        raise ValueError(f'{a.frontend} / {a.mode} 可选后端为 {", ".join(options)}')
    if a.refine == 'hba' and not can_refine(a.frontend, a.backend, live):
        raise ValueError('实时模式不执行 HBA，GLIM 和 KISS-ICP 需要先选原生后端')
    if a.voxel is None:
        a.voxel = old.get('map_voxel', 0.05)
    if a.stride is None:
        default = 1 if a.fusion != 'first' else default_stride(a.frontend, a.backend)
        a.stride = old.get('archive_stride', default)
    if a.fusion != 'first':
        if live or a.frontend not in LIO or a.backend != 'none' or a.refine != 'none':
            raise ValueError('多帧融合仅支持离线 LIO 前端，不与后端或 HBA 同时运行')
        if a.stride != 1 or old.get('archive_stride', 1) != 1:
            raise ValueError('多帧融合需要逐帧点云，请用原包和 --stride 1 重新建图')
        if a.archive and old.get('frames') != ['odom', 'base_link']:
            raise ValueError('多帧融合需要 odom → base_link 归档')
    if not 0 < a.voxel < math.inf or a.frames < 0 or a.stride < 0:
        raise ValueError('体素需为正数，帧数和间隔不能为负')
    if (a.backend != 'none' or a.refine != 'none') and not a.stride:
        raise ValueError('后端优化需要 --stride 大于 0')
    if a.archive and a.stride % old['archive_stride']:
        raise ValueError(f"采样间隔必须是归档间隔 {old['archive_stride']} 的整数倍")
    if a.bag:
        if len(a.bag.parts) == 1:
            a.bag = Path('bags') / a.bag
        manifest = a.bag / 'metadata.yaml'
        if not manifest.is_file() or not any(a.bag.glob('*.mcap')):
            raise ValueError(f'找不到 MCAP 数据包 · {a.bag}')
        import yaml
        try:
            bag = yaml.safe_load(manifest.read_text())['rosbag2_bagfile_information']
        except (yaml.YAMLError, KeyError, TypeError) as error:
            raise ValueError(f'无法解析 {manifest}') from error
        counts = {r['topic_metadata']['name']: r['message_count'] for r in bag['topics_with_message_count']}
        if bag['storage_identifier'] != 'mcap' or not counts.get('/lidar/points'):
            raise ValueError('需要含 /lidar/points 的 MCAP 包')
        if FRONTENDS[a.frontend].use_imu and not counts.get('/lidar/imu'):
            raise ValueError(f'{a.frontend} 需要 /lidar/imu')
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
        raise ValueError('HBA 至少需要 55 个有效关键帧，请减小间隔或增加输入帧数')
    if a.dataset in ('', '.', '..'):
        raise ValueError('无效的数据集名称')
    return a


def summary(a):
    view = ('实时' if a.mode == 'realtime' else '完成后查看') if a.rviz else '关闭'
    fusion = ''
    if a.fusion != 'first':
        note = '复用逐帧归档' if a.archive else '逐帧归档，额外占用磁盘与内存'
        fusion = f"融合    {FUSION[a.fusion]} · {note}\n"
    elif not a.archive and a.mode == 'offline' and a.frontend in LIO and a.backend == a.refine == 'none':
        fusion = f"融合    {FUSION['first']}\n"
    return (f"数据源  {a.archive or a.bag or 'Gazebo'} · {a.mode}\n"
            f"前端    {a.frontend}    后端  {BACKENDS[a.backend]}    精化  {a.refine}\n"
            f"{fusion}"
            f"体素    {a.voxel:g} m    归档/采样间隔  {a.stride or '关闭'}    输入帧数  {a.frames or '全部'}\n"
            f"RViz    {view}    真值评估  {'关闭或无真值' if a.no_eval else '开启'}")


def write(path, info):
    path.write_text(json.dumps(info, ensure_ascii=False, indent=2) + '\n')


def preflight(a):
    if a.fusion in ('near20', 'near20_keep'):
        try:
            from scipy.spatial import cKDTree  # noqa: F401
        except ImportError as error:
            raise ValueError('近距过滤需要 python3-scipy') from error
    if a.backend == 'kiss_slam':
        from navlab_mapping.kiss_native import prepared_root
        prepared_root()
    targets = {'rtabmap': ['rtab'], 'glim': ['glim_native']}.get(a.backend, [])
    if a.refine == 'hba':
        targets.append('hba')
    for target in targets:
        if not os.access(Path('build/navlab_offline') / target, os.X_OK):
            raise ValueError(f'请先执行 ./navlab.sh prepare-backend {target}')


def collect(a, root):
    # The standalone launch appends a timestamp. Move only this run, before creating any links.
    dest = root / 'frontend'
    cmd = ['./navlab.sh', a.frontend, f'output:={root}', f'frames:={a.frames}',
           f'map_voxel:={a.voxel}', f'archive_stride:={a.stride}',
           'rviz:=' + str(a.rviz and a.mode == 'realtime').lower()]
    cmd += (['source:=sim', 'follow:=true', 'headless:=' + str(not a.rviz).lower()] if a.sim else
            ['source:=bag', f'bag:={a.bag}', f'mode:={a.mode}'])
    log = root / 'logs/frontend.log'
    print(f'运行前端 · {log}', flush=True)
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
        raise RuntimeError(f'前端未保存唯一结果，请检查 {log}')
    records[0].parent.rename(dest)
    info = metadata(dest)
    if (result.returncode or info['status'] != 'complete' and not partial_run(info)
            or info['received'] != info['paired'] or not (dest / 'map.pcd').is_file()):
        raise RuntimeError(f'前端状态 {info["status"]}，请检查 {log}')
    if a.bag:
        stats = json.loads((dest / 'source.json').read_text())
        if (stats['sent'] != stats['confirmed'] or stats['sent'] != info['expected']
                or stats['sent'] != info['paired'] + info['initializing']):
            raise RuntimeError(f'前端帧数不一致，请检查 {log}')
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
    print(f'实验目录 · {root}', flush=True)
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
    print('可查看或导出的阶段')
    for stage, folder in stages.items():
        print(f'  {stage} · {folder}')
    if state['evaluation'] == 'evaluation/metrics.csv':
        print(f'评估 · {root}/evaluation/metrics.csv')
    print(f"查看末阶段 · ./navlab.sh view {final}\n导出指定阶段 · ./navlab.sh maps export RUN NAME"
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
        sys.exit(f'建图失败 · {error}')
