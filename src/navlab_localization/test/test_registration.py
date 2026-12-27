"""Run with unittest discover after sourcing the built workspace."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np

from navlab_localization.registration import (
    IDENTITY, METHODS, Localizer, Match, Registration, compose, inverse, settings,
)


class RegistrationTest(unittest.TestCase):
    def test_correction_and_rejection(self):
        odom = np.array([2., 0., 1., 0., 0., 0., 1.])
        origin = np.array([1., 2., 3., 0., 0., 0.6, 0.8])
        expected = compose(origin, odom)
        np.testing.assert_allclose(expected[:3], [1.56, 3.92, 4])
        np.testing.assert_allclose(compose(origin, inverse(origin)), IDENTITY, atol=1e-12)
        adapter = Mock()
        adapter.align.side_effect = [Match('accepted', expected, 2, 100, 0., 1.),
                                     Match('no_support', None, 1, 0, 0., 1.)]
        tracker = Localizer(adapter, IDENTITY)
        tracker.update(10, odom, None)
        np.testing.assert_allclose(tracker.map_odom, origin, atol=1e-12)
        tracker.update(11, odom, None)
        np.testing.assert_allclose(adapter.align.call_args.args[1], expected)
        np.testing.assert_allclose(tracker.map_odom, origin, atol=1e-12)
        self.assertEqual(tracker.last_accepted, 10)
        for stamp in (11, 9):
            with self.assertRaises(ValueError):
                tracker.update(stamp, odom, None)

    def test_invalid_config(self):
        with self.assertRaises(ValueError):
            settings('icp')
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'bad.yaml'
            path.write_text('common: {threads: -1}\ngicp: {junk: 0}\n')
            with self.assertRaises(ValueError):
                settings('gicp', path)

    def test_native_lifecycle(self):
        points = np.random.default_rng(7).uniform(-2, 2, (5000, 3)).astype(np.float32)
        for method in METHODS:
            with self.subTest(method=method), Registration(method, points) as adapter:
                for invalid in (np.zeros((2, 4)), np.empty((0, 3)), [[np.nan, 0, 0]]):
                    with self.assertRaises(ValueError):
                        adapter.align(invalid, IDENTITY)
                with self.assertRaises(ValueError):
                    adapter.align(points, np.zeros(7))
                self.assertEqual(adapter.align(points[:1], IDENTITY).status, 'insufficient_points')
                rejected = adapter.align(points, [100, 0, 0, 0, 0, 0, 1])
                self.assertEqual(rejected.status, 'no_support')
                self.assertIsNone(rejected.map_body)
                match = adapter.align(points, IDENTITY)
                self.assertTrue(match.accepted, match)
                self.assertLess(np.linalg.norm(match.map_body[:3]), 0.1)
                self.assertEqual(match.inliers is None, method == 'ndt')
            adapter.close()
            with self.assertRaises(RuntimeError):
                adapter.align(points, IDENTITY)


if __name__ == '__main__':
    unittest.main()
