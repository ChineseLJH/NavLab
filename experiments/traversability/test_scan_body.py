from dataclasses import asdict
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from scan_body import Body, local_checks, observe, summarize


class LocalScanTest(unittest.TestCase):
    def test_v1_profile_and_closed_surface(self):
        body = Body()
        self.assertEqual(asdict(body), dict(radius=.30, bottom=.17, top=.70, margin=.20))
        self.assertEqual(body.reach, .50)
        points = np.array([[.3, 0, .17], [.2, 0, .70], [.4, 0, .2]])
        self.assertEqual(observe(points, body), (0., 2, 0))

    def test_unknown_and_overhead(self):
        points = np.array([[0., 0., .6], [.4, 0, .1]])
        gap, hits, patch_size = observe(points, Body())
        self.assertTrue(np.isnan(gap))
        self.assertEqual((hits, patch_size), (1, 0))
        result = summarize(np.array([[np.nan, 0, 0]]), np.array([-.1]))
        self.assertIsNone(result['median_abs_m'])
        self.assertEqual(result['missed_frames'], 1)

    def test_tilt_translation_age_and_no_future_scan(self):
        rot = Rotation.from_euler('y', .2)
        poses = np.zeros((7, 8))
        poses[:, 0] = np.arange(7)/10
        poses[:, 4:] = rot.as_quat()
        poses[2:, 1] = .1
        poses[2:, 3] = .01
        far = np.array([[3., 0., 0.]])
        step = rot.inv().apply([[.35, 0., -.33]])
        with patch('scan_body.digest', return_value='00'), patch(
                'scan_body.read_xyz', side_effect=([far, step] + [far]*5)*2):
            rows, _ = local_checks(Path('unused'), poses, Body())
            shifted, _ = local_checks(Path('unused'), poses + [0, 30, 10, -5, 0, 0, 0, 0], Body())
        np.testing.assert_allclose(rows, shifted, atol=1e-12)
        self.assertTrue(np.isnan(rows[:, 0]).all())
        np.testing.assert_allclose(rows[:, 3], [np.nan, np.nan, .01, .01, .01, .01, np.nan], atol=1e-12)
