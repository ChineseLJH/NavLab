"""Compare local observations to same-stamp mesh clearance on north_survey_50."""
import argparse
from collections import deque
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from stair_body import MODEL, clearance, digest, mesh

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'experiments'), str(ROOT/'src/navlab_mapping')]
from body_geometry import Body, PROFILE
from navlab_mapping.saved import read_xyz

BAG = 'bags/building_full_north_survey_inverted_h50cm_ascent_noisy'
HEIGHT = .50  # Nominal sensor height above the moving reference, not a terrain estimate.
WINDOW = 5
PATCH = .12


def observe(relative, body):
    """Input XYZ relative to support, expressed in gravity-aligned local axes."""
    dist2 = relative[:, 0]**2 + relative[:, 1]**2
    z = relative[dist2 <= body.radius**2, 2]
    lower = z[z <= (body.bottom + body.top)/2]
    return (body.bottom - lower.max() if len(lower) else np.nan,
            np.count_nonzero((z >= body.bottom) & (z <= body.top)),
            np.count_nonzero((dist2 <= PATCH**2) & (abs(relative[:, 2]) < .35)))


def local_checks(folder, poses, body):
    # Neither ground truth nor a prior map is used here. Never look ahead.
    history = deque(maxlen=WINDOW)
    checksum = sha256()
    rows = []
    for pose in poses:
        file = folder/'clouds'/f'{round(pose[0]*1e9)}.pcd'
        checksum.update(bytes.fromhex(digest(file)))
        xyz = Rotation.from_quat(pose[4:]).apply(read_xyz(file))
        if not np.isfinite(xyz).all():
            raise ValueError(f'Invalid scan: {file}')
        # Retain all candidates for each window, checking the crop bound below.
        keep = (abs(xyz[:, 0]) <= 1.5) & (abs(xyz[:, 1]) <= 1.5)
        history.append((pose[1:4], xyz[keep]))
        now = pose[1:4] - [0., 0., HEIGHT]
        if any(np.max(abs(pos[:2]-now[:2])) + body.radius > 1.5 for pos, _ in history):
            raise ValueError('Window exceeds local crop')
        frames = [xyz + (pos-now) for pos, xyz in history]
        rows.append((*observe(frames[-1], body), *observe(np.concatenate(frames), body)))
    return np.array(rows), checksum.hexdigest()


def summarize(observed, reference):
    gap, hits, patch = observed.T
    valid = np.isfinite(gap)
    error = gap[valid] - reference[valid]
    return dict(no_lower=int((~valid).sum()), empty_centre=int((patch == 0).sum()),
                hit_frames=int((hits > 0).sum()),
                missed_frames=int(((reference <= 0) & (hits == 0)).sum()),
                extra_frames=int(((reference > 0) & (hits > 0)).sum()),
                median_abs_m=float(np.median(abs(error))) if valid.any() else None,
                p95_abs_m=float(np.percentile(abs(error), 95)) if valid.any() else None,
                max_optimism_m=float(error.max()) if valid.any() else None)


def run(folder, scene, out):
    meta = json.loads((folder/'run.json').read_text())
    poses = np.loadtxt(folder/'frontend.tum')
    if (meta['bag'] != BAG or meta['status'] != 'complete' or meta['frontend'] != 'pointlio'
            or meta['frames'] != ['odom', 'base_link'] or meta['archive_stride'] != 1
            or poses.shape != (meta['paired'], 8) or not np.isfinite(poses).all()
            or not np.allclose(np.diff(poses[:, 0]), .1)):
        raise ValueError('Expected the complete 10 Hz north_survey_50 frontend archive')
    if out.exists():
        raise FileExistsError(out)
    body = Body()
    observed, clouds_hash = local_checks(folder, poses, body)

    truth = np.loadtxt(folder/'ground_truth.tum')
    if not np.isfinite(truth).all() or not np.all(np.diff(truth[:, 0]) > 0):
        raise ValueError('Invalid reference trajectory')
    ids = np.searchsorted(truth[:, 0], poses[:, 0])
    if ids[-1] >= len(truth) or not np.array_equal(truth[ids, 0], poses[:, 0]):
        raise ValueError('Missing same-stamp ground truth')
    # Zero-length segments score only the instants of the scans.
    support = truth[ids, 1:4] - [0., 0., HEIGHT]
    values = clearance(mesh(scene), np.repeat(support, 2, axis=0), body)[::2]
    if np.any(values[:, 2]) or np.any(values[:, 1] <= 0):
        raise ValueError('Middle or overhead contact needs a separate score')
    reference = values[:, 0]
    paired = np.isfinite(observed[:, 0]) & np.isfinite(observed[:, 3])
    report = dict(version=3, profile=PROFILE, body_m=asdict(body), sensor_height_m=HEIGHT,
                  window_frames=WINDOW, patch_radius_m=PATCH, bag=BAG, frontend=str(folder),
                  model_sha256=MODEL, clouds_digest_sha256=clouds_hash,
                  inputs_sha256={f: digest(folder/f) for f in ('frontend.tum', 'ground_truth.tum', 'run.json')},
                  frames=len(poses), mesh_hit_frames=int((reference <= 0).sum()),
                  single=summarize(observed[:, :3], reference),
                  recent=summarize(observed[:, 3:], reference),
                  paired_frames=int(paired.sum()),
                  paired_single=summarize(observed[paired, :3], reference[paired]),
                  paired_recent=summarize(observed[paired, 3:], reference[paired]))
    out.mkdir(parents=True, exist_ok=False)
    np.savetxt(out/'frames.csv', np.column_stack((poses[:, 0], support, reference, observed)),
               delimiter=',', fmt='%.10g', comments='',
               header='stamp_s,x,y,z,mesh_m,single_m,single_hits,single_patch,recent_m,recent_hits,recent_patch')
    result = json.dumps(report, indent=2, allow_nan=False)
    (out/'results.json').write_text(result+'\n')
    print(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--folder', type=Path, default=Path('data/mapping')/Path(BAG).name/'20270101_163802_266092/frontend')
    parser.add_argument('--scene', type=Path, default=Path.home()/'Datasets/Gazebo/models/legbot')
    args = parser.parse_args()
    run(args.folder, args.scene, args.out)
