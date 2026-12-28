"""A delayed or missing global fix must not hide search costs or invent poses."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'benchmark'))
from run import summarize
from navlab_mapping.offline import read_tum


class ReplayTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.out = Path(directory.name)
        self.log = self.out / 'gicp.jsonl'
        self.corrections = self.out / 'gicp.txt'
        self.trajectory = self.out / 'gicp.tum'
        self.stamps = [0, 10, 20, 30]
        self.poses = np.tile(np.eye(4), (4, 1, 1))

    def score(self, statuses, init='3d_bbs'):
        with self.log.open('w') as f:
            for t, status, ms in zip([0, 20], statuses, [5000, 10], strict=True):
                print(json.dumps(dict(stamp_ns=t, status=status, elapsed_ms=ms, cpu_ms=2*ms,
                                      rss_kib=4096 if not t else 2048)), file=f)
        return summarize(self.out, 'gicp', init, [0, 20], self.stamps, self.poses, self.poses)

    def test_late_fix(self):
        self.corrections.write_text('20 1 10 20 2048 0 0 0 0 0 0 1\n')
        stats = self.score(['bbs_timeout', 'accepted'])
        self.assertEqual(stats['skipped_updates'], 1)
        self.assertEqual(stats['first_stamp_ns'], 20)
        self.assertEqual(stats['p50_ms'], 2505)
        self.assertEqual(stats['cpu_mean_ms'], 5010)
        self.assertEqual(stats['rss_mib'], 4)
        self.assertEqual(read_tum(self.trajectory)[0], [20, 30])

    def test_no_fix(self):
        self.corrections.touch()
        stats = self.score(['bbs_timeout', 'bbs_no_match'])
        self.assertEqual(stats['status'], 'uninitialized')
        self.assertEqual(stats['skipped_updates'], 2)
        self.assertEqual(stats['p50_ms'], 2505)
        self.assertNotIn('rmse_cm', stats)
        self.assertFalse(self.trajectory.exists())

    def test_missing_correction_is_not_an_initialization_delay(self):
        self.corrections.write_text('20 1 10 20 2048 0 0 0 0 0 0 1\n')
        with self.assertRaises(ValueError):
            self.score(['accepted', 'accepted'])

    def test_identity_applies_before_first_success(self):
        self.corrections.write_text('0 0 5000 10000 4096 0 0 0 0 0 0 1\n20 1 10 20 2048 0 0 0 0 0 0 1\n')
        stats = self.score(['no_support', 'accepted'], 'identity')
        self.assertEqual(stats['skipped_updates'], 0)
        self.assertEqual(read_tum(self.trajectory)[0], self.stamps)
