"""Checks for the batch selection, reference alignment and report interfaces."""
import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from benchmark import common_stamps
from navlab_evaluation.benchmark import Evaluator, export_csv
from navlab_mapping.offline import parse_args, save_tum, select


class BenchmarkTest(unittest.TestCase):
    def test_common_exact_ns(self):
        with TemporaryDirectory() as tmp:
            paths = [Path(tmp) / f'{i}.tum' for i in (1, 2)]
            stamps = list(range(1799999999000000001, 1799999999000000113))
            for path, seq in zip(paths, [stamps[2:], stamps[:-1]]):
                save_tum(path, seq, [[0, 0, 0, 0, 0, 0, 1]] * len(seq))
            selected, count = common_stamps(paths, 2)
            self.assertEqual(selected, stamps[2:-1:2])
            self.assertEqual(count, 109)
            with self.assertRaisesRegex(ValueError, '55'):
                common_stamps(paths, 3)

    def test_missing_or_reversed_poses(self):
        for times in ([1, 2], [3, 1], [3, 3], []):
            with self.assertRaises(ValueError):
                select(([1, 3], np.zeros((2, 7))), times)

    def test_kiss_entry(self):
        args = parse_args(['bag', '--native', 'kiss_slam', '--frames', '321', '--stride', '5'])
        self.assertEqual(args.native, 'kiss_slam')
        self.assertIsNone(args.trajectory)
        self.assertEqual(args.frames, 321)
        self.assertEqual(args.stride, 5)

    def test_same_rigid_transform_for_map_and_trajectory(self):
        truth = np.array([[0., 0, 0, 0, 0, 0, 1], [1., 0, 0, 0, 0, 0, 1]])
        points = np.array([[0., 0, 0], [1., 0, 0]])
        estimates = np.array([[3., 4, 0, 0, 0, 1, 0], [2., 4, 0, 0, 0, 1, 0]])
        evaluator = Evaluator(truth, points)
        row = evaluator.score('glim', 'back', estimates, estimates[:, :3])
        self.assertAlmostEqual(row['rmse_cm'], 0)
        self.assertAlmostEqual(row['angle_deg'], 0)
        self.assertAlmostEqual(row['f1_pct'], 100)
        self.assertEqual(len(evaluator.images), 6)
        estimates[1, 0] += 0.5
        row = evaluator.score('glim', 'front', estimates, estimates[:, :3])
        self.assertAlmostEqual(row['end_cm'], 50)
        self.assertAlmostEqual(row['f1_pct'], 50)
        row = evaluator.score('glim', 'front', estimates, points + 100)
        self.assertEqual(row['f1_pct'], 0)
        with TemporaryDirectory() as tmp:
            export_csv(Path(tmp), [1000000001, 2000000002], [row])
            with (Path(tmp) / 'errors.csv').open(encoding='utf-8-sig') as f:
                self.assertEqual(list(csv.reader(f))[-1], ['2.000000002', '50.0'])


if __name__ == '__main__':
    unittest.main()
