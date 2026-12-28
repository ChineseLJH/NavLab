import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from grid import (at, cells, clearance, project, replay_start, sample, BLOCKED,
                  FREE, GROUND, HEIGHT, ORIGIN, RES, STEP, UNKNOWN, WIDTH)


class ProjectionTest(unittest.TestCase):
    def test_height_band_and_priority(self):
        points = np.array([[.05, .05, GROUND + h] for h in (0., .45)]
                          + [[.15, .05, GROUND - .08], [.25, .05, GROUND + 1.5],
                             [.35, .05, GROUND + .11], [.45, .05, GROUND + .20]])
        grid = project(points)
        np.testing.assert_array_equal(at(grid, points[1:, :2]),
                                      [BLOCKED, FREE, UNKNOWN, UNKNOWN, BLOCKED])
        self.assertEqual(at(grid, (-.05, .05)), UNKNOWN)

    def test_lower_left_and_bounds(self):
        np.testing.assert_array_equal(cells(ORIGIN), [0, 0])
        last = np.add(ORIGIN, np.array([WIDTH - .5, HEIGHT - .5]) * RES)
        np.testing.assert_array_equal(cells(last), [WIDTH - 1, HEIGHT - 1])
        with self.assertRaises(ValueError):
            project(np.array([[-7.01, 0., GROUND]]))
        with self.assertRaises(ValueError):
            at(np.zeros((HEIGHT, WIDTH)), [59., 0.])

    def test_sampling_includes_bends(self):
        path = np.array([[0., 0.], [.026, 0.], [.026, .016]])
        points = sample(path)
        self.assertLessEqual(np.linalg.norm(np.diff(points, axis=0), axis=1).max(), STEP)
        for point in path:
            self.assertTrue(np.all(points == point, axis=1).any())

    def test_distance_to_edge_and_corner(self):
        grid = np.array([[BLOCKED, FREE], [FREE, UNKNOWN]])
        for offset, distance in [([.05, .05], 0.), ([.14, .06], .04), ([.13, .14], .05)]:
            self.assertAlmostEqual(clearance(grid, BLOCKED, np.add(ORIGIN, [offset])), distance)

    def test_replay_rejects_mismatched_map_and_bad_status(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            info = dict(map='test', sha256={'map.pcd': 'a'}, init='3d_bbs', frontend='pointlio',
                        frames=['odom', 'base_link'], bag='bags/building_full_03')
            (folder / 'results.json').write_text(json.dumps(info))
            with self.assertRaisesRegex(ValueError, 'same 04 map'):
                replay_start(folder, dict(map='test', sha256={'map.pcd': 'b'}))
            (folder / 'gicp.jsonl').write_text('{"stamp_ns": 50700000000, "status": "rejected"}')
            with self.assertRaisesRegex(ValueError, 'rejected'):
                replay_start(folder, info)
