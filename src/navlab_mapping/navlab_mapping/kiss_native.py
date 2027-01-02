"""Stream Gazebo snapshot XYZ to an isolated KISS-SLAM process."""
import json
from pathlib import Path
import shutil
import struct
import subprocess

from .i18n import tr
from .recorder import xyz


def prepared_root():
    import yaml

    root = Path('build/navlab_kiss')
    files = ('sources.json', 'packages.txt', 'venv/bin/python')
    if not all((root / item).is_file() for item in files):
        raise RuntimeError(tr('Run ./navlab.sh prepare-backend kiss_slam first'))
    sources = json.loads((root / 'sources.json').read_text())
    repos = yaml.safe_load(Path('src/third_party/third_party.repos').read_text())['repositories']
    if any(sources[k] != repos['kiss-' + k]['version'] for k in ('icp', 'slam')):
        raise RuntimeError(tr('KISS pins changed. Run ./navlab.sh prepare-backend kiss_slam'))
    return root


def run_kiss(bag, out, limit, meta):
    from sensor_msgs.msg import PointCloud2
    from .snapshots import messages

    root = prepared_root()
    folder = out / 'kiss_slam'
    folder.mkdir()
    for name in ('sources.json', 'packages.txt'):
        shutil.copyfile(root / name, folder / name)
    cmd = [root / 'venv/bin/python', '-I', Path(__file__).with_name('kiss_worker.py'), folder]
    with (out / 'kiss_slam.log').open('x') as log, subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT) as proc:
        count = 0
        for t, msg in messages(bag, '/lidar/points', PointCloud2):
            points = xyz(msg)
            if not len(points):
                raise ValueError(tr('Empty cloud at {0}').format(t))
            proc.stdin.write(struct.pack('<qq', t, len(points)))
            proc.stdin.write(points.astype('<f4', copy=False).tobytes())
            count += 1
            if limit and count >= limit:
                break
        proc.stdin.write(bytes(16))
    if proc.returncode:
        raise RuntimeError(tr('KISS-SLAM exited with {0}, see {1}').format(proc.returncode, log.name))
    stats = json.loads((folder / 'stats.json').read_text())
    if stats['frames'] != count:
        raise ValueError(tr('KISS-SLAM frame count mismatch'))
    meta.update(kiss_input_frames=count, submaps=stats['submaps'], closures=len(stats['closures']))
    return folder / 'after.tum'
