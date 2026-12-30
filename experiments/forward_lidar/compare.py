"""Compare first-pose-aligned north ascents on the same geometric windows."""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/navlab_mapping'))
from navlab_mapping.catalog import check
from navlab_mapping.saved import read_xyz


def rms_cm(error):
    return float(100*np.sqrt(np.mean(error**2)))


def measure(mount):
    folder = Path('maps')/f'building_full_north_{mount}_ascent_noisy/v001'
    meta = check(folder)
    run = Path(meta['source_run'])
    track = np.loadtxt(folder/'frontend.tum')
    truth = np.loadtxt(run/'ground_truth.tum')
    truth = truth[np.searchsorted(truth[:, 0], track[:, 0])]
    np.testing.assert_array_equal(truth[:, 0], track[:, 0])
    xyz = truth[:, 1:4]
    rotation = Rotation.from_quat(truth[0, 4:])*Rotation.from_quat(track[0, 4:]).inv()
    estimate = rotation.apply(track[:, 1:4]-track[0, 1:4])+xyz[0]
    err = estimate-xyz
    dist = np.linalg.norm(err, axis=1)
    start = np.flatnonzero(np.linalg.norm(xyz-xyz[0], axis=1) > .001)[0]
    # Match the straightaway by position, independent of the initial idle period.
    delta = np.linalg.norm(xyz-[11.287, -4.437, 2.159], axis=1)
    i = delta.argmin()
    j = np.searchsorted(track[:, 0], track[i, 0]+1.-1e-6)
    if delta[i] > .1 or abs(track[j, 0]-track[i, 0]-1) > 1e-6 or xyz[j, 0]-xyz[i, 0] < 1.1:
        raise ValueError('Missing second-floor corridor segment')
    row = dict(mount=mount, frames=len(track), points=meta['points'],
               rmse_cm=rms_cm(dist), after_start_cm=rms_cm(dist[start:]),
               peak_cm=100*dist.max(), end_cm=100*dist[-1], height_rmse_cm=rms_cm(err[:, 2]),
               corridor_start_s=track[i, 0], true_x_m=xyz[j, 0]-xyz[i, 0],
               est_x_m=estimate[j, 0]-estimate[i, 0], delta_x_cm=100*(err[j, 0]-err[i, 0]))
    for floor, (x, y, sign, z) in enumerate([(7.7, 5.2, -1, .095), (21.8, -3.06, 1, 1.595),
                                            (21.8, -3.08, 1, 3.07)], 1):
        u = (xyz[:, 1]-y)*sign
        mask = ((abs(xyz[:, 0]-x) < .95) & (u > -.82) & (u < 8.93)
                & (abs(xyz[:, 2]-z-u*.156-.6) < .24))
        if not mask.any():
            raise ValueError(f'Missing flight {floor}')
        row[f'flight{floor}_xyz_cm'] = rms_cm(dist[mask])
        row[f'flight{floor}_lateral_cm'] = rms_cm(err[mask, 0])
    if mount.startswith('tilt'):
        for stamp in track[:, 0]:
            scan = read_xyz(run/'clouds'/f'{round(stamp*1e9)}.pcd')
            if not np.isfinite(scan).all():
                raise ValueError(f'Nonfinite archived points at {stamp}')
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rows = [measure(name) for name in ('tilt30deg', 'tilt45deg', 'vertical_forward', 'inverted')]
    with args.output.open('x') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
