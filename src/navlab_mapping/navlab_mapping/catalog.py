"""Discover local experiments and publish self-contained 3D localization maps."""
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
from tempfile import TemporaryDirectory


def partial_run(info):
    return info.get('status') == 'limited' or (
        info.get('status') == 'interrupted' and info.get('source') == 'sim')


def metadata(folder):
    info = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    src = info.get('source') if isinstance(info, dict) and 'schema' in info else info
    if (not isinstance(src, dict) or not src.get('frontend') or not src.get('status')
            or not all(isinstance(src.get(k), (int, float)) and 0 < src[k] < math.inf
                       for k in ('paired', 'points', 'map_voxel'))):
        raise ValueError(f'无效的 run.json · {folder}')
    return info


def runs(root=Path('data')):
    """Read small manifests only, never traverse per-frame clouds or vendor trees."""
    found = []
    for parent, dirs, files in os.walk(root):
        dirs[:] = [d for d in dirs if d not in {
            'clouds', 'pcd', 'build', 'install', 'log', 'legacy-simulation', '.git'}]
        if 'map.pcd' not in files or 'run.json' not in files:
            continue
        folder = Path(parent)
        try:
            info = metadata(folder)
            if 'schema' in info:  # Exported map copies may also live under experiment inputs.
                continue
            if info['status'] == 'complete' or partial_run(info):
                found.append(((folder / 'map.pcd').stat().st_mtime_ns, folder, info))
        except (OSError, ValueError):
            continue
    return [(p, m) for _, p, m in sorted(found, reverse=True)]


def versions(folder):
    return sorted((p for p in folder.glob('v*') if re.fullmatch(r'v[0-9]+', p.name)),
                  key=lambda p: int(p.name[1:]), reverse=True)


def resolve_map(ref, root=Path('maps')):
    if not re.fullmatch(r'\w[\w-]*(/v[0-9]+)?', ref):
        raise ValueError('请使用地图名或 名称/v001')
    folder = root / ref
    if '/' not in ref:
        choices = versions(folder)
        if not choices:
            raise ValueError(f'没有地图 {ref}，请用 ./navlab.sh maps 查看')
        folder = choices[0]
    if not (folder / 'run.json').is_file():
        raise ValueError(f'找不到地图 · {folder}')
    return folder


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def validate(folder, info):
    import numpy as np
    from .offline import read_tum
    from .saved import read_map

    xyz = read_map(folder)
    if len(xyz) != info['points'] or not np.isfinite(xyz).all():
        raise ValueError('地图点数不符或含有非有限坐标')
    stamps, _ = read_tum(folder / info['trajectory'])
    if len(stamps) != info['paired']:
        raise ValueError('轨迹长度与入图帧数不符')
    return [xyz.min(axis=0).tolist(), xyz.max(axis=0).tolist()]


def check(folder):
    info = metadata(folder)
    if (info.get('schema') != 'navlab.map.v1' or info.get('map_frame') != 'map'
            or info.get('trajectory') not in ('frontend.tum', 'optimized.tum')
            or info.get('id') != f'{folder.parent.name}/{folder.name}'):
        raise ValueError(f'地图清单无效 · {folder}')
    for name in ('map.pcd', info['trajectory']):
        if digest(folder / name) != info['sha256'][name]:
            raise ValueError(f'校验失败 · {folder/name}')
    if validate(folder, info) != info['bounds_m']:
        raise ValueError('地图范围与清单不符')
    return info


def export_map(run, name, root=Path('maps'), allow_partial=False):
    if not re.fullmatch(r'\w[\w-]*', name):
        raise ValueError('地图名请用文字、数字、下划线或短横线，不能以短横线开头')
    src = metadata(run)
    if 'schema' in src:
        raise ValueError('请从原始实验目录导出')
    status = src.get('status')
    if partial_run(src):
        if not allow_partial:
            raise ValueError('仅有部分路程，确认需要后可加 --allow-partial')
    elif status != 'complete':
        raise ValueError(f'无法导出未完成的实验 · {status}')
    paired = src['paired']
    if (paired <= 0 or src.get('received', paired) != paired or src.get('poses', paired) != paired
            or (src.get('expected') and paired + src.get('initializing', 0) != src['expected'])):
        raise ValueError('扫描帧数与配对记录不一致')
    frame = src.get('map_frame') or (src.get('frames') or ['odom'])[0]
    if frame not in ('odom', 'map'):
        raise ValueError(f'不支持的原始坐标系 · {frame}')
    trajectory = 'optimized.tum' if 'backend' in src else 'frontend.tum'
    parent = root / name
    if parent.is_symlink():
        raise ValueError('地图名称目录不能是符号链接')
    parent.mkdir(parents=True, exist_ok=True)
    previous = versions(parent)
    version = int(previous[0].name[1:]) + 1 if previous else 1
    dest = parent / f'v{version:03d}'
    info = dict(schema='navlab.map.v1', id=f'{name}/{dest.name}',
                created_utc=datetime.now(timezone.utc).isoformat(timespec='seconds'),
                map_frame='map', source_frame=frame, map_from_source_xyz_xyzw=[0, 0, 0, 0, 0, 0, 1],
                source_run=str(run), source=src, trajectory=trajectory, paired=paired,
                points=src['points'], map_voxel=src['map_voxel'], floors=[], navigation_grids=[])
    # Only a fully validated copy becomes visible as a version. Never link to data/.
    with TemporaryDirectory(dir=parent, prefix='.export-') as tmp:
        staging = Path(tmp)
        files = ('map.pcd', trajectory)
        for file in files:
            shutil.copyfile(run / file, staging / file)
        info['bounds_m'] = validate(staging, info)
        info['sha256'] = {file: digest(staging / file) for file in files}
        (staging / 'run.json').write_text(
            json.dumps(info, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        # Keep exported files readable across the container bind mount.
        staging.chmod(parent.stat().st_mode & 0o755)
        if dest.exists():
            raise FileExistsError(f'版本已存在 · {dest}')
        staging.rename(dest)
    return dest
