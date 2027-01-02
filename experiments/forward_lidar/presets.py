"""Record one or more BuildingFull presets sequentially with a noisy IMU."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
from typing import NamedTuple


class Preset(NamedTuple):
    route_name: str
    direction: str
    pitch_deg: int
    height_m: float

    @property
    def name(self):
        mount = {0: 'upright', 90: 'vertical_forward', 180: 'inverted'}.get(
            self.pitch_deg, f'tilt{self.pitch_deg}deg')
        height = '_h50cm' if self.height_m == .50 else ''
        return f'building_full_{self.route_name}_{mount}{height}_{self.direction}_noisy'

    def label(self):
        route = {'north': '北线', 'south': '南线',
                 'north_survey': '北线二三楼补扫', 'north_loops': '北线逐层绕行'}[self.route_name]
        direction = {'ascent': '上楼', 'descent': '下楼', 'short': '室外前七点'}[self.direction]
        return f'{route} · {self.pitch_deg}° · {self.height_m:.2f} m · {direction}'


PRESETS = {
    'south_short': Preset('south', 'short', 0, .70),
    'north_inverted_50': Preset('north', 'ascent', 180, .50),
    'south_upright_70': Preset('south', 'ascent', 0, .70),
    'north_inverted_70': Preset('north', 'ascent', 180, .70),
    'north_forward_up': Preset('north', 'ascent', 90, .70),
    'north_forward_down': Preset('north', 'descent', 90, .70),
    'north_tilt30': Preset('north', 'ascent', 30, .70),
    'north_tilt45': Preset('north', 'ascent', 45, .70),
    'south_inverted_50': Preset('south', 'ascent', 180, .50),
    'north_survey_50': Preset('north_survey', 'ascent', 180, .50),
    'north_loops_50': Preset('north_loops', 'ascent', 180, .50),
}


def outputs(name):
    for base in (name, name + datetime.now().strftime('_repeat_%Y%m%d_%H%M%S_%f')):
        bag, work = Path('bags')/base, Path('data/recordings')/base
        if not any(p.exists() or p.is_symlink() for p in (bag, work)):
            return bag, work
    raise FileExistsError(base)


def capture(preset, bag, work):
    from record import record
    from verify import verify

    bag.parent.mkdir(exist_ok=True)
    record(bag=bag.absolute(), work=work.absolute(), **preset._asdict())
    result = verify(bag.absolute(), **preset._asdict())
    result.update(route=preset.route_name, direction=preset.direction, imu_profile='noisy')
    with (work/'result.json').open('x') as out:
        json.dump(result, out, indent=2)
        out.write('\n')
    print(f'核验通过 · {work}/result.json\n./navlab.sh mapping --bag {bag.name} --frontend pointlio --stride 1')


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('names', nargs='*', metavar='NAME')
    parser.add_argument('--list', action='store_true', help='列出带噪声 IMU 录包配置')
    parser.add_argument('--dry-run', action='store_true', help='只预览配置与输出位置')
    args = parser.parse_args()
    if args.list or not args.names:
        print('预设 · 带噪声 IMU · 同名时另存')
        for key, preset in PRESETS.items():
            print(f'{key:20} {preset.label()} · {preset.name}')
        return
    for name in args.names:
        if name not in PRESETS:
            parser.error(f'未知录包预设 {name}，用 --list 查看')
    if len(set(args.names)) != len(args.names):
        parser.error('请勿在同一批次重复指定同一预设')
    for name in args.names:
        preset = PRESETS[name]
        bag, work = outputs(preset.name)
        print(f'{name} · {preset.label()} · noisy\n{bag}\n{work}', flush=True)
        if not args.dry_run:
            gib = 3 if preset.direction == 'short' else 9
            output = bag.parent if bag.parent.is_dir() else Path('.')
            if shutil.disk_usage(output).free < gib * 2**30:
                print(f'注意，{output} 剩余空间不足 {gib} GiB，请关注录包磁盘空间。', file=sys.stderr)
            capture(preset, bag, work)


if __name__ == '__main__':
    main()
