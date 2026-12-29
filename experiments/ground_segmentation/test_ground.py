import unittest

import numpy as np

from methods import candidates, height_band
from run import measure, references, summarize


class GroundTest(unittest.TestCase):
    def test_original_order(self):
        np.testing.assert_array_equal(candidates(4, [3, 1]), [False, True, False, True])
        self.assertFalse(candidates(3, []).any())
        for bad in ([-1], [0, 0], [4], [.1]):
            with self.assertRaises(ValueError):
                candidates(4, bad)

    def test_masks_do_not_remove_other_points(self):
        xyz = np.array([[0, 0, -.70], [1, 0, -.5], [0, 0, .3]], dtype=np.float32)
        mask, _ = measure(height_band(.70), xyz)
        np.testing.assert_array_equal(mask, [True, False, False])
        np.testing.assert_array_equal(xyz[~mask], xyz[1:])
        with self.assertRaises(ValueError):
            measure(lambda p: p[:, 0], xyz)
        with self.assertRaises(ValueError):
            measure(lambda p: p.fill(0) or mask, xyz)

    def test_reference_surface(self):
        xyz = np.array([[7.7, 5.20, .095], [7.7, 5.20, .045], [7.7, 5.20, 1.]])
        regions = references(xyz, [7.7, 5., .70])
        np.testing.assert_array_equal(regions['stairs12'], [True, False, False])

    def test_missing_evidence_is_not_a_zero_rate(self):
        row = dict(method='test', ms=1., ground=0, probe_n=0, probe_hits=0)
        self.assertIsNone(summarize([row])['test']['probes']['probe']['fraction'])
