"""Render round-one translation errors and registration costs from a replay."""
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot(folder):
    truth = np.loadtxt(folder / 'truth.tum')
    colors = ['#626b79', '#1e64b1', '#00805d', '#be5a19', '#8245a2']
    fig, (position, cost) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout='constrained')
    for color, method, label in zip(colors, ['lio', 'icp', 'gicp', 'vgicp', 'ndt'],
                                    ['Point-LIO', 'PCL ICP (two stages)', 'GICP', 'VGICP', 'NDT-OMP'],
                                    strict=True):
        if not (folder / f'{method}.tum').exists():
            continue
        trajectory = np.loadtxt(folder / f'{method}.tum')
        np.testing.assert_array_equal(trajectory[:, 0], truth[:, 0])
        error = 100 * np.linalg.norm(trajectory[:, 1:4] - truth[:, 1:4], axis=1)
        position.plot(truth[:, 0] - truth[0, 0], error, color=color, label=label, lw=1.25)
        if method != 'lio':
            rows = np.loadtxt(folder / f'{method}.txt', ndmin=2)
            cost.plot(rows[:, 0]*1e-9 - truth[0, 0], rows[:, 2], color=color, lw=1.05)
    position.legend(ncols=5, loc='lower left', bbox_to_anchor=(0, 1), frameon=False)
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


if __name__ == '__main__':
    plot(Path(sys.argv[1]))
