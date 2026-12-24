"""Single registry used before ROS setup and by the installed launch and nodes."""
from typing import NamedTuple


class Frontend(NamedTuple):
    prefix: str
    use_imu: bool
    voxel: float


FRONTENDS = {
    'kiss_icp': Frontend('kiss', False, 1.0),
    'fastlio2': Frontend('fastlio', True, 0.30),
    'pointlio': Frontend('pointlio', True, 0.30),
    'dlio': Frontend('dlio', True, 0.25),
    'glim': Frontend('glim', True, 0.25),
}


if __name__ == '__main__':
    import sys
    name = sys.argv[1]
    if name in ('-h', '--help'):
        print('Usage: ./navlab.sh [' + '|'.join(FRONTENDS) + ' [launch arguments...]] or ./navlab.sh view [run directory]')
    elif name in FRONTENDS:
        print('libnavlab_' + FRONTENDS[name].prefix + '.so')
    else:
        print('Unknown frontend:', name, file=sys.stderr)
        sys.exit(2)
