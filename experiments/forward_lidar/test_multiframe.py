"""Small checks for offline frame consensus, independent of ROS or a GPU."""
import unittest

import numpy as np

from multiframe import closer_support, representatives, votes


class FusionTests(unittest.TestCase):
    def test_only_one_vote_per_frame(self):
        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        scans = [np.repeat([[.001, 0., 0.]], 100, axis=0),
                 np.array([[.039, 0., 0.], [-.01, 0., 0.]]),
                 np.array([[.041, 0., 0.]])]
        chunks = [votes(scan, pose, .05) for scan in scans]
        keys = np.concatenate([k for k, _ in chunks])
        points = np.concatenate([p for _, p in chunks])
        frames = np.concatenate([np.full(len(k), i) for i, (k, _) in enumerate(chunks)])
        chosen, frame, support, first = representatives(keys, points, frames)
        np.testing.assert_array_equal(support, [1, 3])
        np.testing.assert_allclose(chosen[:, 0], [-.01, .039])
        np.testing.assert_array_equal(frame, [1, 1])
        np.testing.assert_array_equal(frames[first], [1, 0])

    def test_multiple_groups_and_deterministic_ties(self):
        keys = np.tile(np.arange(25001), 2)
        points = np.zeros((len(keys), 3))
        points[25001:, 0] = .02
        xyz, frame, count, _ = representatives(keys, points, np.arange(len(keys)))
        np.testing.assert_array_equal(count, np.full(25001, 2))
        np.testing.assert_array_equal(frame, np.arange(25001))
        np.testing.assert_array_equal(xyz, np.zeros_like(xyz))

    def test_bad_voxel_or_point(self):
        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        with self.assertRaises(ValueError):
            votes(np.zeros((1, 3)), pose, 0.)
        with self.assertRaises(ValueError):
            votes(np.full((1, 3), np.nan), pose, .05)

    def test_sparse_voxels_need_a_nearer_competitor(self):
        xyz = np.array([[7., 0., 0.], [7., .06, 0.], [7., .30, 0.], [7., .36, 0.]])
        origins = np.array([[0., 0., 0.], [5., 0., 0.]])
        counts = np.array([1, 10, 1, 10])
        support = closer_support(xyz, np.array([0, 1, 0, 0]), counts, origins)
        np.testing.assert_array_equal(support, [10, 0, 0, 0])
        np.testing.assert_array_equal(counts*100 >= support*20, [False, True, True, True])


if __name__ == '__main__':
    unittest.main()
