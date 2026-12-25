#!/usr/bin/env python3
"""Compare TUM trajectories in the initial body frame, without fitting the rest of the route."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def load(path):
    data = np.loadtxt(path, ndmin=2)
    if (len(data) < 2 or data.shape[1] != 8 or not np.isfinite(data).all()
            or np.any(np.diff(data[:, 0]) <= 0)):
        raise ValueError(f'Expected increasing TUM poses in {path}')
    return data


def relative(xyz, rotations):
    origin = rotations[0].inv()
    return origin.apply(xyz - xyz[0]), origin * rotations


def evaluate(folder, truth_path, stage='frontend'):
    est = load(folder / f'{stage}.tum')
    suffix = '' if stage == 'frontend' else '_' + stage
    gt = load(truth_path)
    t = est[:, 0]
    right = np.searchsorted(gt[:, 0], t).clip(1, len(gt)-1)
    exact = (gt[right, 0] == t) | (gt[right-1, 0] == t)
    mask = ((t >= gt[0, 0]) & (t <= gt[-1, 0]) &
            (exact | (gt[right, 0] - gt[right-1, 0] <= 0.1 + 1e-8)))
    if mask.sum() < 2:
        raise ValueError('Insufficient timestamp overlap with ground truth')
    t = t[mask]
    xyz = np.column_stack([np.interp(t, gt[:, 0], axis) for axis in gt[:, 1:4].T])
    ref, rq = relative(xyz, Slerp(gt[:, 0], Rotation.from_quat(gt[:, 4:]))(t))
    pred, pq = relative(est[mask, 1:4], Rotation.from_quat(est[mask, 4:]))
    pos = np.linalg.norm(pred-ref, axis=1)
    angle = np.rad2deg((rq.inv()*pq).magnitude())
    elapsed = t - t[0]
    metrics = dict(alignment='first common pose', estimated=len(est), matched=len(t),
                   exact=int(exact.sum()), position_rmse_m=float(np.sqrt(np.mean(pos**2))),
                   position_max_m=float(pos.max()), final_error_m=float(pos[-1]),
                   orientation_max_deg=float(angle.max()), orientation_peak_s=float(elapsed[angle.argmax()]))
    (folder / f'evaluation{suffix}.json').write_text(json.dumps(metrics, indent=2) + '\n')
    print(json.dumps(metrics, indent=2))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, figsize=(10, 9), gridspec_kw={'height_ratios': [2, 1, 1]},
                             constrained_layout=True)
    for route, name, color in [(ref, 'Ground truth', '#147577'), (pred, stage.upper(), '#d14c25')]:
        axes[0].plot(*route[:, :2].T, label=name, color=color, lw=1.3)
    axes[0].set(xlabel='X (m)', ylabel='Y (m)', aspect='equal')
    axes[0].legend()
    for ax, values, label in zip(axes[1:], [pos, angle], ['Position error (m)', 'Orientation error (deg)']):
        ax.plot(elapsed, values, color='#d14c25', lw=1.2)
        ax.set(xlabel='Elapsed time (s)', ylabel=label)
    for ax in axes:
        ax.grid(alpha=0.2)
    fig.savefig(folder / f'trajectory{suffix}.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--truth', type=Path, help='Reference TUM file')
    parser.add_argument('--stage', choices=['frontend', 'rtab', 'hba', 'optimized'], default='frontend')
    args = parser.parse_args()
    evaluate(args.folder, args.truth or args.folder / 'ground_truth.tum', args.stage)
