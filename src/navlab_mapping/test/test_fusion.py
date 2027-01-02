"""Regression checks for observed voxel representatives and near20 filtering."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from navlab_mapping.fusion import closer_support, fuse, representatives


class FusionTests(unittest.TestCase):
    def test_representative_is_observed_and_ties_prefer_earlier_frame(self):
        points = np.array([[0, 0, 0], [1, 0, 0], [.02, 0, 0], [2, 0, 0]], dtype='f4')
        xyz, frames, counts, _ = representatives(
            np.array([1, 2, 1, 3]), points, np.array([0, 0, 1, 1]))
        np.testing.assert_array_equal(xyz, points[[0, 1, 3]])
        np.testing.assert_array_equal(frames, [0, 0, 1])
        np.testing.assert_array_equal(counts, [2, 1, 1])

    def test_near20_compares_only_local_and_closer_observations(self):
        xyz = np.array([[0, 0, 0], [.08, 0, 0], [.1, 0, 0], [.15, 0, 0]])
        poses = np.array([[6, 0, 0], [1, 0, 0]])
        # The strongest local return was observed too far away. The strongest
        # close return lies outside the 12 cm neighbourhood of the first point.
        support = closer_support(xyz, np.array([0, 1, 0, 1]), np.array([1, 8, 50, 99]), poses)
        np.testing.assert_array_equal(support, [8, 0, 99, 0])

    def test_unknown_method_rejected_before_creating_output(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            with self.assertRaisesRegex(ValueError, 'Unknown fusion method|未知融合方法'):
                fuse(root, root / 'fusion', .05, 'unknown')
            self.assertFalse((root / 'fusion').exists())
