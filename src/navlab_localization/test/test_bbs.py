"""Tests for the default pre-tracking global search."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from navlab_localization.bbs import BBS, bbs_settings
from navlab_localization.registration import IDENTITY, Localizer, Match


class BBSTest(unittest.TestCase):
    def test_config_limits(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'config.yaml'
            for key, value in (('min_points', 900), ('depth', 0), ('resolution_m', 0.0001),
                               ('threads', 1.5), ('timeout_ms', -1), ('min_score', 1)):
                with self.subTest(key=key):
                    path.write_text(yaml.safe_dump({**bbs_settings(), key: value}))
                    with self.assertRaises(ValueError):
                        bbs_settings(path)

    def test_retry_and_handoff(self):
        search, adapter = Mock(), Mock()
        match = Match('accepted', np.array(IDENTITY), 3, 100, 1., 8.)
        search.initialize.side_effect = [Match('bbs_timeout', None, 0, None, None, 1.), match]
        adapter.align.return_value = match
        tracker = Localizer(adapter, None, search)
        odom = np.array([4., -8., 1., 0., 0., 0.8, 0.6])
        self.assertFalse(tracker.update(1, odom, None).accepted)
        self.assertIsNone(tracker.map_odom)
        with self.assertRaises(RuntimeError):
            tracker.predict(odom)
        self.assertTrue(tracker.update(2, odom, None).accepted)
        search.close.assert_called_once()
        np.testing.assert_allclose(tracker.predict(odom), IDENTITY, atol=1e-10)
        tracker.update(3, odom, None)
        self.assertEqual(search.initialize.call_count, 2)
        adapter.align.assert_called_once()
        with self.assertRaises(ValueError):
            Localizer(adapter, IDENTITY, search)

    def test_gravity_and_correction_gate(self):
        search = BBS.__new__(BBS)
        search._lib = Mock()
        search._handle = 1
        search.options = bbs_settings()
        scan = np.random.default_rng(8).uniform(-4, 4, (2500, 3)).astype('f')
        odom = np.r_[[99., 6., 7.], Rotation.from_euler('ZYX', [1., .12, -.2]).as_quat()]
        tilt = Rotation.from_euler('YX', [.12, -.2])
        expected = Rotation.from_euler('z', -.7) * tilt

        def query(handle, xyz, count, result):
            self.assertEqual(count, search.options['max_points'])
            result[:] = [1., 2., 3., -.7, .9]
            return 0

        search._lib.bbs_search.side_effect = query
        adapter = Mock()
        adapter.align.return_value = Match('accepted', np.array(IDENTITY), 5, 500, 1., 3.)
        match = search.initialize(adapter, odom, scan)
        guess = adapter.align.call_args.args[1]
        np.testing.assert_allclose(guess, np.r_[[1., 2., 3.], expected.as_quat()])
        self.assertEqual(match.status, 'bbs_inconsistent')
        self.assertIsNone(match.map_body)
        self.assertEqual(match.bbs_score, .9)

    def test_native_index_lifecycle(self):
        xyz = np.random.default_rng(10).uniform(-4, 4, (2000, 3)).astype('f')
        search = BBS(xyz)
        self.addCleanup(search.close)
        adapter = Mock()
        adapter.align.side_effect = lambda scan, guess: Match('accepted', guess, 3, 100, 1., 5.)
        self.assertEqual(search.initialize(adapter, IDENTITY, xyz + 80).status, 'insufficient_points')
        adapter.align.assert_not_called()
        self.assertTrue(search.initialize(adapter, IDENTITY, xyz).accepted)
        search.close()
        with self.assertRaises(RuntimeError):
            search.initialize(adapter, IDENTITY, xyz)
