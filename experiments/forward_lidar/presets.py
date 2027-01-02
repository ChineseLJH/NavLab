"""Record one or more BuildingFull presets sequentially with a noisy IMU."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.i18n import tr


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
        route = {'north': tr('North route'), 'south': tr('South route'),
                 'north_survey': tr('North route with extra scans on floors 2 and 3'), 'north_loops': tr('North route with a loop on each floor')}[self.route_name]
        direction = {'ascent': tr('Ascent'), 'descent': tr('Descent'), 'short': tr('First seven outdoor waypoints')}[self.direction]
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
    print(tr('Bag verified · {0}/result.json\n./navlab.sh mapping --bag {1} --frontend pointlio --stride 1').format(work, bag.name))


def main():
    parser = argparse.ArgumentParser(description=tr('Record one or more BuildingFull presets sequentially with a noisy IMU.'), allow_abbrev=False)
    parser.add_argument('names', nargs='*', metavar='NAME')
    parser.add_argument('--list', action='store_true', help=tr('List recording presets with noisy IMU'))
    parser.add_argument('--dry-run', action='store_true', help=tr('Preview settings and output paths only'))
    args = parser.parse_args()
    if args.list or not args.names:
        print(tr('Presets · noisy IMU · existing bags are preserved'))
        for key, preset in PRESETS.items():
            print(f'{key:20} {preset.label()} · {preset.name}')
        return
    for name in args.names:
        if name not in PRESETS:
            parser.error(tr('Unknown recording preset {0}. Use --list to see presets').format(name))
    if len(set(args.names)) != len(args.names):
        parser.error(tr('Specify each preset only once per batch'))
    for name in args.names:
        preset = PRESETS[name]
        bag, work = outputs(preset.name)
        print(f'{name} · {preset.label()} · noisy\n{bag}\n{work}', flush=True)
        if not args.dry_run:
            gib = 3 if preset.direction == 'short' else 9
            output = bag.parent if bag.parent.is_dir() else Path('.')
            if shutil.disk_usage(output).free < gib * 2**30:
                print(tr('Warning: less than {1} GiB free at {0}. Monitor disk space while recording.').format(output, gib), file=sys.stderr)
            capture(preset, bag, work)


if __name__ == '__main__':
    main()
