"""Prepare NavLab's BuildingFull resources on the host, or validate a mounted copy."""
import argparse
import hashlib
from pathlib import Path
import sys
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'navlab_mapping'))
from navlab_mapping.i18n import tr

REV = '44eddc6646213f04181811cee406d270eb66e92f'
BASE = f'https://raw.githubusercontent.com/Robot-Nav/Legbot_3D_Nav/{REV}/src/legbot_bringup'
CONFIG = b'''<?xml version="1.0"?>
<model>
  <name>BuildingFull</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
'''
UPSTREAM = {
    'BuildingFull/model.sdf': '493314868933bab909c034ce9b64a96519c35c6a70550958f298f32f5c3da62a',
    'Building.dae': '40656559c56f37320789c779e59f7db4d4d3d7fcb4387cbaff3010d2cbe9fdc0',
    'Building/model.config': 'e5d0bdbb6d09e86d9a86ef7d59be0abd4d95c636982e7cc5182834171b7f4c99',
    'Building/model.sdf': 'e2e141cea16a52c8b4b90e7be81b9ce3c2279bfdadac3d4c11ceede1890333f3',
}


def materialize(name, source):
    if name == 'BuildingFull/model.config':
        return CONFIG
    world = name == 'BuildingFull/model.sdf'
    relative = 'worlds/Building.sdf' if world else 'models/'+name
    if source:
        data = (source/'src/legbot_bringup'/relative).read_bytes()
    else:
        with urllib.request.urlopen(f'{BASE}/{relative}', timeout=60) as response:
            data = response.read()
    if hashlib.sha256(data).hexdigest() != UPSTREAM[name]:
        raise ValueError(tr('{0} does not match Legbot_3D_Nav at {1}').format(relative, REV))
    if world:
        # Keep the upstream arena, replacing its world systems with NavLab's.
        arena = data[data.index(b'    <!-- 64 x 32'):data.index(b'  </world>')]
        return (b'<?xml version="1.0"?>\n<sdf version="1.9">\n'
                b'  <model name="BuildingFull">\n    <static>true</static>\n'
                + arena.replace(b'model://Building', b'model://legbot/Building')
                + b'  </model>\n</sdf>\n')
    if name == 'Building/model.sdf':
        return data.replace(b'model://Building.dae', b'model://legbot/Building.dae')
    return data


def prepare(root, source=None, download=False):
    expected = dict(UPSTREAM)
    expected['Building/model.sdf'] = 'fce280e87255d856d412697216c48f573f99e200fceb7e75e11094789e26e3d9'
    expected['BuildingFull/model.sdf'] = '9fbd782672d5a507cfb83a1723c03dcfbde79626ede4bc84f136db553c0a31ca'
    expected['BuildingFull/model.config'] = hashlib.sha256(CONFIG).hexdigest()
    pending = {}
    for name, digest in expected.items():
        path = root/name
        if path.exists() or path.is_symlink():
            data = path.read_bytes()
        elif not (source or download):
            raise FileNotFoundError(tr('Missing {0}. Run ./navlab.sh prepare-scene --download on the host').format(path))
        else:
            data = materialize(name, source)
            pending[path] = data
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(tr('{0} differs from the experiment version. Check or back up the model before replacing it.').format(path))
    for path, data in pending.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('xb') as output:
            output.write(data)
    print(tr('BuildingFull scene verified · {0} · {1} files added').format(root, len(pending)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=tr("Prepare NavLab's BuildingFull resources on the host, or validate a mounted copy."))
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--download', action='store_true', help=tr('Download missing scene and building files from a pinned commit'))
    group.add_argument('--source', type=Path, help=tr('Path to an existing Legbot_3D_Nav checkout'))
    group.add_argument('--check', action='store_true', help=tr('Verify the five local files only (default)'))
    base = Path('/datasets') if Path('/.dockerenv').exists() else Path.home()/'Datasets'
    parser.add_argument('--dest', type=Path, default=base/'Gazebo/models/legbot')
    args = parser.parse_args()
    try:
        prepare(args.dest, args.source, args.download)
    except (OSError, ValueError) as error:
        if args.download:
            print(tr('Download failed. Try ./navlab.sh prepare-scene --source PATH_TO_LEGBOT'), file=sys.stderr)
        sys.exit(str(error))
