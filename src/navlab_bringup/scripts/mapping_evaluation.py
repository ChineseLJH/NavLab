"""Independent ground-truth scoring. Never write to a reused frontend archive."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

from navlab_mapping.i18n import tr
from navlab_mapping.offline import read_tum, rebuild, select
from navlab_mapping.saved import read_xyz


def native_truth(bag, path):
    from nav_msgs.msg import Odometry
    from navlab_mapping.snapshots import messages

    with path.open('x') as stream:
        for stamp, msg in messages(bag, '/ground_truth/odom', Odometry, frame='odom'):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            sec, ns = divmod(stamp, 10**9)
            print(f'{sec}.{ns:09d}', p.x, p.y, p.z, q.x, q.y, q.z, q.w, file=stream)


def evaluate(a, root, front):
    out = root / 'evaluation'
    out.mkdir()
    truth = out / 'ground_truth.tum'
    if (front / 'ground_truth.tum').is_file():
        shutil.copyfile(front / 'ground_truth.tum', truth)
    else:
        native_truth(a.bag, truth)
    stages = [('front', front / 'frontend.tum')]
    if (root / 'backend').exists():
        stages.append(('back', root / 'backend/optimized.tum'))
    if (root / 'hba').exists():
        stages.append(('direct' if len(stages) == 1 else 'final', root / 'hba/optimized.tum'))
    stamps = read_tum(stages[-1][1])[0]
    if len(stamps) < 2 or not truth.stat().st_size:
        print(tr('Skipping evaluation · insufficient ground truth or poses'))
        return 'insufficient'
    reference = read_tum(truth)
    if len(stages) == 1 or not set(stamps).issubset(reference[0]):
        # The existing trajectory evaluator interpolates short gaps but map F1 needs exact stamps.
        script = Path(__file__).resolve().parents[2] / 'navlab_evaluation/scripts/evaluate_trajectory.py'
        for stage, path in stages:
            folder = out / stage
            folder.mkdir()
            shutil.copyfile(path, folder / path.name)
            subprocess.run([sys.executable, script, folder, '--truth', truth, '--stage', path.stem], check=True)
        return 'trajectory'

    from navlab_evaluation.benchmark import Evaluator, export_csv
    print(tr('Evaluating {0} shared timestamps').format(len(stamps)), flush=True)
    (out / 'pcd').symlink_to(os.path.relpath(stages[-1][1].parent / 'pcd', out))
    poses = select(reference, stamps)[1]
    rebuild(out, poses, a.voxel, 'reference.pcd')
    evaluator = Evaluator(poses, read_xyz(out / 'reference.pcd'))
    # Keep the archived stage labels independent of the terminal language.
    labels = {'front': tr('Frontend'), 'back': tr('Backend'),
              'direct': tr('HBA only'), 'final': tr('Backend + HBA')}
    rows = []
    for stage, path in stages:
        track = read_tum(path)
        poses = select(track, stamps)[1]
        cloud = path.parent / 'map.pcd'
        if stage == 'front' and (track[0] != stamps or a.archive):
            cloud = out / 'frontend_sampled.pcd'
            rebuild(out, poses, a.voxel, cloud.name)
        row = evaluator.score('kiss_slam' if a.backend == 'kiss_slam' else a.frontend,
                              stage, poses, read_xyz(cloud))
        if a.backend == 'none':
            row['backend'] = 'none'
        row['file'] = os.path.relpath(cloud, root)
        rows.append(row)
        print(f"{labels[stage]} · RMSE {row['rmse_cm']:.2f} cm · F1 {row['f1_pct']:.2f}%")
    export_csv(out, stamps, rows)
    return 'evaluation/metrics.csv'
