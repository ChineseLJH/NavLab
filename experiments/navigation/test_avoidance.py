import unittest

import numpy as np

from avoidance import GOAL, obstacles, plan, track
from grid import BLOCKED, FREE, GROUND, HEIGHT, WIDTH, UNKNOWN, at, cells, sample


class AvoidanceTest(unittest.TestCase):
    def test_block_and_replan(self):
        grid = np.full((HEIGHT, WIDTH), FREE, np.uint8)
        start, goal = [0., 0.], [8.05, .05]
        first = plan(grid, start, goal)
        x, y = cells([4., 0.])
        grid[y-6:y+7, x-6:x+7] = BLOCKED
        self.assertTrue(np.any(at(grid, sample(first)) == BLOCKED))
        second = plan(grid, start, goal)
        self.assertTrue(np.all(at(grid, sample(second)) == FREE))
        self.assertGreater(np.max(np.abs(second[:, 1])), 1.3)
        grid[:, x] = UNKNOWN
        self.assertIsNone(plan(grid, start, goal))
        self.assertIsNone(plan(grid, [4., 0.], GOAL))

    def test_height_counts_and_bounds(self):
        points = np.repeat([[1., 1., GROUND+.4], [2., 2., GROUND],
                            [3., 3., GROUND+.3], [0., 0., GROUND+2.],
                            [-20., 0., GROUND+.4]], [3, 3, 2, 3, 3], axis=0)
        x, y = cells([1., 1.])
        np.testing.assert_array_equal(obstacles(points, (HEIGHT, WIDTH)), [y*WIDTH+x])

    def test_body_frame_and_stop(self):
        path = np.array([[0., 0.], [1., 0.], [2., 0.]])
        vx, vy, yaw = track(path, path[0], np.pi / 2)
        self.assertAlmostEqual(vx, 0.)
        self.assertLess(vy, 0.)
        self.assertLess(yaw, 0.)
        self.assertEqual(track(path, path[-1], 0.), (0., 0., 0.))


class PluginInputsTest(unittest.TestCase):
    def test_costs_and_limits(self):
        from plugins import inflate, limit

        grid = np.full((35, 35), FREE, np.uint8)
        grid[17, 17] = BLOCKED
        grid[0, 0] = UNKNOWN
        cost = inflate(grid)
        self.assertEqual(cost[0, 0], 254)
        self.assertEqual(cost[17, 17], 254)
        self.assertEqual(cost[17, 20], 253)
        self.assertTrue(252 > cost[17, 21] > cost[17, 25] > cost[17, 32] == 0)
        np.testing.assert_allclose(limit([.6, -.8, 1.]), [.39, -.52, .65])
        with self.assertRaises(ValueError):
            limit([.1, np.nan, .1])

    def test_smoothed_path_interior_and_endpoints(self):
        from plugins import validate

        grid = np.full((HEIGHT, WIDTH), FREE, np.uint8)
        x, y = cells([0., 0.])
        grid[y, x] = UNKNOWN
        route = np.array([[-1., 0.], [-1., 1.], [1., 1.], [1., 0.]])
        self.assertGreater(validate(grid, route, route), .9)
        with self.assertRaises(ValueError):
            validate(grid, route, route[[0, -1]])
        with self.assertRaises(ValueError):
            validate(grid, route, route[:-1])
        with self.assertRaises(ValueError):
            validate(grid, route, np.array([route[0], [-8., 2.], route[-1]]))

    def test_cross_track_uses_segments(self):
        from compare import cross_track

        path = np.array([[0., 0.], [2., 0.], [2., 0.]])
        np.testing.assert_allclose(cross_track(np.array([[1., .01], [3., 0.]]), path), [.01, 1.])
