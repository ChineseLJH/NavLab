from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from full_map import horizontal, sensor_heights, split
from navlab_mapping.saved import read_xyz


class FullMapTests(unittest.TestCase):
    def test_stacked_surfaces_and_vertical_wall(self):
        x, y = np.meshgrid(np.arange(7), np.arange(7))
        lower = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size))) * .12
        upper = lower + [0., 0., 1.5]
        samples = np.vstack([lower, upper, [2., 1., .5]])
        mask = horizontal(samples)
        self.assertTrue(mask[24] and mask[73])
        self.assertFalse(mask[-1])
        wall = lower[:, [2, 1, 0]]
        self.assertFalse(horizontal(wall).any())

    def test_match_sources_and_skip_empty_frames(self):
        with TemporaryDirectory() as tmp:
            file = Path(tmp) / 'index.npz'
            trajectory = np.array([[0, 0, z] for z in [1., 2., 3.]])
            hashes = {'map.pcd': 'a', 'frontend.tum': 'b'}
            np.savez(file, ends=[2, 2, 3], map_sha256='a', trajectory_sha256='b')
            np.testing.assert_equal(sensor_heights(file, hashes, trajectory, 3), [1., 1., 3.])
            with self.assertRaises(ValueError):
                sensor_heights(file, hashes, trajectory, 4)
            with self.assertRaises(ValueError):
                sensor_heights(file, dict.fromkeys(hashes, 'wrong'), trajectory, 3)

    def test_pcd_partition(self):
        with TemporaryDirectory() as tmp:
            xyz = np.arange(18, dtype=np.float32).reshape(-1, 3)
            mask = np.array([True, False, True, False, False, True])
            split(Path(tmp), xyz, mask)
            rebuilt = np.empty_like(xyz)
            rebuilt[mask] = read_xyz(Path(tmp) / 'ground.pcd')
            rebuilt[~mask] = read_xyz(Path(tmp) / 'remaining.pcd')
            np.testing.assert_array_equal(rebuilt, xyz)
