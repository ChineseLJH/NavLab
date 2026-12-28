"""Render pose errors and all registration attempts, including failed initialization."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot(folder):
    truth = np.loadtxt(folder / 'truth.tum', ndmin=2)
    meta = folder / 'results.json'
    info = json.loads(meta.read_text()) if meta.exists() else {}
    colors = ['#626b79', '#1e64b1', '#00805d', '#be5a19', '#8245a2']
    fig, (position, cost) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout='constrained')
    for color, method, label in zip(colors, ['lio', 'icp', 'gicp', 'vgicp', 'ndt'],
                                    [info.get('frontend', 'LIO'), 'PCL ICP (two stages)', 'GICP', 'VGICP', 'NDT-OMP'],
                                    strict=True):
        if method == 'lio' and info.get('init') == '3d_bbs':
            continue
        if method != 'lio':
            log = folder / f'{method}.jsonl'
            attempts = [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []
            if attempts and 'elapsed_ms' in attempts[0]:
                times = np.array([a['stamp_ns'] for a in attempts]) * 1e-9
                elapsed = [a['elapsed_ms'] for a in attempts]
            elif (folder / f'{method}.tum').exists():
                # Older experiments only stored costs in the correction log.
                rows = np.loadtxt(folder / f'{method}.txt', ndmin=2)
                times, elapsed = rows[:, 0] * 1e-9, rows[:, 2]
            else:
                continue
            cost.plot(times - truth[0, 0], elapsed, color=color, label=label, lw=1.05, marker='.', ms=3)
        if not (folder / f'{method}.tum').exists():
            continue
        trajectory = np.loadtxt(folder / f'{method}.tum', ndmin=2)
        reference = truth[-len(trajectory):]
        np.testing.assert_array_equal(trajectory[:, 0], reference[:, 0])
        error = 100 * np.linalg.norm(trajectory[:, 1:4] - reference[:, 1:4], axis=1)
        position.plot(reference[:, 0] - truth[0, 0], error, color=color, label=label, lw=1.25)
    if position.lines:
        position.legend(ncols=5, loc='lower left', bbox_to_anchor=(0, 1), frameon=False)
    else:
        position.text(.5, .5, 'No global fix', ha='center', transform=position.transAxes)
    if cost.lines:
        cost.legend(ncols=4, frameon=False)
    position.set_ylabel('3D position error (cm)')
    position.set_ylim(bottom=0)
    cost.set_yscale('log')
    cost.set_ylabel('Registration time (ms, log scale)')
    cost.set_xlabel('Elapsed simulation time (s)')
    for ax in (position, cost):
        ax.grid(alpha=0.2)
        ax.margins(x=0)
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(folder / 'curves.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    plot(Path(sys.argv[1]))
