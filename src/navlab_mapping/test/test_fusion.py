"""Protect only isolated, directly observed gaps in the near20 surface."""
import unittest

import numpy as np

from navlab_mapping.fusion import isolated_points


class IsolatedPointTests(unittest.TestCase):
    def setUp(self):
        self.ring = [[x/10, y/10, 0.] for x in (-1, 0, 1) for y in (-1, 0, 1) if x or y]

    def recovered(self, survivors, rejected, support=None):
        # Negative nonzero grid center exercises PCT's relative indexing.
        center = np.array([-1.25, -22.75], dtype='f4')
        xyz = np.array(survivors + rejected, dtype='f4')
        xyz[:, :2] += center
        counts = np.ones(len(xyz), dtype=int)
        if support:
            counts[len(survivors):] = support
        keep = np.arange(len(xyz)) < len(survivors)
        mask = isolated_points(xyz, counts, keep, center)
        self.assertFalse(mask[keep].any())
        return mask[~keep].tolist()

    def test_strongest_sample_and_stable_tie(self):
        self.assertEqual(self.recovered(self.ring, [[0., 0., 0.], [.01, 0., 0.], [-.01, 0., 0.]],
                                        [1, 4, 4]), [False, True, False])

    def test_support_never_crosses_an_edge_or_fills_a_patch(self):
        self.assertEqual(self.recovered(self.ring[:-1], [[0., 0., 0.], self.ring[-1]]), [False, False])
        for extra in ([[0., 0., .13]], [[.08, 0., .05]], [[.11, .1, .0]] * 96):
            self.assertEqual(self.recovered(self.ring + extra, [[0., 0., 0.]]), [False])
        self.assertEqual(self.recovered([], [[0., 0., 0.]]), [False])
        self.assertEqual(self.recovered(self.ring, []), [])

    def test_missing_surface_only_and_independent_stacked_floors(self):
        high = [[x, y, 1.5] for x, y, _ in self.ring]
        candidates = [[0., 0., 0.], [0., 0., 1.5]]
        self.assertEqual(self.recovered(self.ring + high, candidates), [True, True])
        self.assertEqual(self.recovered(self.ring + high + [[0., 0., 0.]], candidates), [False, True])
        self.assertEqual(self.recovered(self.ring, [[0., 0., 1.5]]), [False])
