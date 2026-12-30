"""Full-frame inverted mount comparison at 50 and 70 cm, in the same building."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'/p) for p in ('navlab_mapping', 'navlab_evaluation')]
from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum, select, rebuild
from navlab_mapping.recorder import transform
from navlab_mapping.saved import read_xyz
from navlab_evaluation.benchmark import Evaluator, rms

STAGES = {'front': ('frontend.tum', 'map.pcd'), 'direct': ('hba.tum', 'map.pcd'),
          'back': ('rtab.tum', 'rtab.pcd'), 'final': ('optimized.tum', 'map.pcd')}


def inputs(folder, experiment, stage):
    meta = check(folder)
    src = Path(meta['source_run'])
    stamps, initial = read_tum(src/'frontend.tum')
    _, truth = select(read_tum(src/'ground_truth.tum'), stamps)
    if (meta['source']['archive_stride'] != 1 or meta['source']['frontend'] != 'pointlio'
            or meta['map_voxel'] != .05 or not np.all(np.diff(stamps) == 100000000)
            or digest(src/'frontend.tum') != meta['sha256']['frontend.tum']):
        raise ValueError('Expected full-frame Point-LIO with 5 cm voxels')
    path = folder
    if stage != 'front':
        path, = (experiment/('direct' if stage == 'direct' else 'chain')).glob('*/run.json')
        path = path.parent
        run = json.loads((path/'run.json').read_text())
        if (run['status'] != 'complete' or run['paired'] != len(stamps) or not run['hba']
                or run['bag'] != meta['source']['bag'] or run['map_voxel'] != .05
                or run['backend'] != ('none' if stage == 'direct' else 'rtabmap')
                or list(map(int, (path/'timestamps_ns.txt').read_text().split())) != stamps):
            raise ValueError('Unexpected or incomplete backend')
        original, seed = read_tum(path/'frontend.tum')
        if original != stamps:
            raise ValueError('Unexpected backend timestamps')
        np.testing.assert_allclose(seed, initial, atol=1e-12, rtol=0)
    trajectory, pcd = STAGES[stage]
    times, poses = read_tum(path/trajectory)
    if times != stamps:
        raise ValueError('Output timestamps changed')
    return src, stamps, truth, poses, path/pcd


def alignment(truth, poses):
    rot = Rotation.from_quat(truth[0, 3:])*Rotation.from_quat(poses[0, 3:]).inv()
    return lambda pts: rot.apply(pts-poses[0, :3])+truth[0, :3]


def reference(src, stamps, truth, out):
    out.mkdir()
    (out/'pcd').mkdir()
    # The reference sees the exact same body scans as all four estimators.
    for i, t in enumerate(stamps):
        (out/'pcd'/f'{i}.pcd').symlink_to((src/'clouds'/f'{t}.pcd').resolve())
    rebuild(out, truth, .05, 'reference.pcd')
    # A common physical patch at the third-floor turn. Keep the two viewing
    # directions separate and reuse each return across all four estimates.
    selected = []
    floor_samples = [[], [], [], []]
    h = truth[0, 2]
    for i, (stamp, gt) in enumerate(zip(stamps, truth)):
        body = read_xyz(src/'clouds'/f'{stamp}.pcd')
        xyz = transform(body, gt)
        if gt[2] > 1. and gt[2] < 4.:
            mask = (np.abs(xyz-[20.3, -7., 2.91]) < [.60, .50, .07]).all(axis=1)
            if mask.any():
                selected.append(np.c_[np.full(mask.sum(), i), body[mask], xyz[mask, 2]])
        x, y, z = gt[:3]
        for j, (level, zone) in enumerate([(0., x < -16.), (1.46, 10 < x < 18 and abs(y+4.5)<.2),
                                         (2.96, abs(x-19)<.2 and abs(y)<3.),
                                         (4.44, 10 < x < 18 and abs(y+4.5)<.2)]):
            if zone and abs(z-level-h)<.004:
                local = xyz-gt[:3]
                mask = ((np.linalg.norm(local[:, :2], axis=1)<1.25)
                        & (local[:, 2]<-.3) & (local[:, 2]>-.95))
                if mask.sum()>20:
                    floor_samples[j].append(-np.median(local[mask, 2]))
    if not all(floor_samples):
        raise ValueError('Missing flat floor samples')
    np.save(out/'turn.npy', np.concatenate(selected))
    (out/'reference.json').write_text(json.dumps(dict(source=str(src), frames=len(stamps),
        height_m=[float(np.median(v)) for v in floor_samples],
        samples=list(map(len, floor_samples))), indent=2)+'\n')


def measure(folder, experiment, stage, out):
    src, stamps, truth, poses, pcd = inputs(folder, experiment, stage)
    ref = json.loads((out/'reference.json').read_text())
    if ref['source'] != str(src) or ref['frames'] != len(stamps):
        raise ValueError('Wrong reference for this stage')
    project = alignment(truth, poses)
    err = 100*(project(poses[:, :3])-truth[:, :3])
    dist = np.linalg.norm(err, axis=1)
    evaluator = Evaluator(truth, read_xyz(out/'reference.pcd'))
    score = evaluator.score('pointlio', stage, poses, read_xyz(pcd))
    np.testing.assert_allclose(score['rmse_cm'], rms(dist), atol=1e-7)
    moving = np.flatnonzero(np.linalg.norm(truth[:, :3]-truth[0, :3], axis=1)>.001)[0]
    row = dict(height_cm=round(100*truth[0, 2]), stage=stage, frames=len(stamps),
               after_start_cm=rms(dist[moving:]), height_rmse_cm=rms(err[:, 2]),
               horizontal_rmse_cm=rms(np.linalg.norm(err[:, :2], axis=1)),
               max_step_m=float(np.linalg.norm(np.diff(poses[:, :3], axis=0), axis=1).max()),
               over_1m=int((dist>100).sum()), peak_time_s=stamps[dist.argmax()]/1e9)
    for k in ('rmse_cm','peak_cm','end_cm','angle_deg','precision_pct','coverage_pct','f1_pct','points'):
        row[k] = score[k]
    x, y, z = truth[:, :3].T
    for j, (cx, cy, sign, cz) in enumerate([(7.7, 5.2, -1, .095), (21.8, -3.06, 1, 1.595),
                                           (21.8, -3.08, 1, 3.07)], 1):
        u = (y-cy)*sign
        mask = ((abs(x-cx)<.95) & (u>-.82) & (u<8.93)
                & (abs(z-cz-u*.156-(z[0]-.10))<.24))
        if not mask.any():
            raise ValueError('Missing stair segment')
        row[f'flight{j}_xyz_cm'] = rms(dist[mask])
        row[f'flight{j}_lateral_cm'] = rms(err[mask, 0])
        row[f'flight{j}_height_cm'] = rms(err[mask, 2])
    sample = np.load(out/'turn.npy')
    ids = sample[:, 0].astype(int)
    projected = project(Rotation.from_quat(poses[ids, 3:]).apply(sample[:, 1:4])+poses[ids, :3])[:, 2]
    above = truth[ids, 2] > sample[:, 4]
    for key, mask in [('top', above), ('bottom', ~above)]:
        row[key+'_returns'] = int(mask.sum())
        row[key+'_frames'] = len(np.unique(ids[mask]))
        if mask.any():
            row[key+'_bias_cm'] = float(100*np.median(projected[mask]-sample[mask, 4]))
        else:
            row[key+'_bias_cm'] = None
    for key, value in [('turn_separation_cm', projected), ('truth_separation_cm', sample[:, 4])]:
        row[key] = (float(100*(np.median(value[above])-np.median(value[~above])))
                    if above.any() and (~above).any() else None)
    row.update(pcd=str(pcd), sha256=digest(pcd))
    with (out/(stage+'.csv')).open('x') as stream:
        writer = csv.DictWriter(stream, row.keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerow(row)
    np.savetxt(out/(stage+'_error.csv'), np.c_[np.asarray(stamps)/1e9, err, dist],
               header='time_s,x_cm,y_cm,z_cm,position_cm', comments='', delimiter=',', fmt='%.8f')
    print(row, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('stage', choices=['reference', *STAGES])
    args = parser.parse_args()
    out = args.experiment/'evaluation'
    if args.stage == 'reference':
        reference(*inputs(args.map, args.experiment, 'front')[:3], out)
    else:
        measure(args.map, args.experiment, args.stage, out)
