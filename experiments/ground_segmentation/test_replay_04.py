import unittest

import numpy as np

from navlab_mapping.recorder import VoxelMap
from replay_04 import Representatives


class ReplayTests(unittest.TestCase):
    def test_matches_recorder_with_repeats_and_negative_coordinates(self):
        frames = [
            np.array([[.11, 0., .13], [-.01, .01, .01], [.12, .01, .12]]),
            np.array([[.11, 0., .13], [-.03, .02, .02]]),
            np.array([[.11, 0., -.12], [.11, 0., .13], [-.03, .12, .12]]),
        ]
        recorder = VoxelMap(.05)
        for frame in frames:
            recorder.insert(frame)
        expected = np.frombuffer(recorder.map_xyz, dtype='<f4').reshape(-1, 3)
        reps = Representatives(expected, .05)
        labels = np.zeros(len(expected), dtype=bool)
        for frame, indices in zip(frames, [[1, 0], [], [2, 0]], strict=True):
            segment, idx = reps.append(frame)
            np.testing.assert_array_equal(idx, indices)
            labels[segment] = (frame[:, 2] > .1)[idx]
        self.assertEqual(reps.stop, len(expected))
        np.testing.assert_array_equal(labels, expected[:, 2] > .1)

    def test_mismatched_map_order_is_rejected(self):
        points = np.array([[0., 0., 0.], [.15, .15, .15]])
        with self.assertRaisesRegex(ValueError, 'Map row mismatch'):
            Representatives(points[::-1], .05).append(points)
