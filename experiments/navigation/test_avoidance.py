from pathlib import Path
import unittest

import numpy as np

from avoidance import GOAL, RADIUS, frozen_route, obstacles, plan, track
from grid import BLOCKED, FREE, GROUND, HEIGHT, WIDTH, UNKNOWN, at, cells, sample


class AvoidanceTest(unittest.TestCase):
    def test_frozen_detour_uses_current_grid_and_pose(self):
        grid = np.full((HEIGHT, WIDTH), FREE, np.uint8)
        route = np.array([GOAL-[2., 0.], GOAL-[1., 0.], GOAL])
        plans = [dict(xy=[(GOAL-[1., 1.]).tolist(), GOAL.tolist()]), dict(xy=route.tolist())]
        np.testing.assert_array_equal(frozen_route(plans, 1, grid, route[1]), route)
        with self.assertRaises(ValueError):
            frozen_route(plans, 2, grid, route[1])
        with self.assertRaises(ValueError):
            frozen_route(plans, 1, grid, route[1]+[0., .25])
        with self.assertRaises(ValueError):
            frozen_route([plans[0], dict(xy=route[:-1])], 1, grid, route[1])
        x, y = cells(route[1])
        grid[y, x] = BLOCKED
        with self.assertRaises(ValueError):
            frozen_route(plans, 1, grid, route[1])

    def test_shared_radius_matches_static_planner(self):
        import yaml
        from body_geometry import Body

        config = yaml.safe_load(Path(__file__).with_name('planner.yaml').read_text())
        params = config['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(RADIUS, Body().radius)
        self.assertEqual(params['robot_radius'], RADIUS)
        self.assertEqual(params['footprint_padding'], 0.)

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


class SearchTest(unittest.TestCase):
    def test_heuristic_matches_dijkstra_without_cutting_corners(self):
        from avoidance import search, scipy_search
        ends = np.array([[0, 0], [11, 7]])
        valid = np.ones((8, 12), dtype=bool)
        cost = np.ones_like(valid, dtype=float)
        valid[0, 1] = valid[1, 0] = False
        self.assertIsNone(search(valid, cost, ends)[0])
        valid[:] = True
        self.assertLess(search(valid, cost, ends)[2], search(valid, cost, ends, False)[2])
        rng = np.random.default_rng(7)
        for _ in range(30):
            valid = rng.random((8, 12)) > .18
            valid[0, 0] = valid[-1, -1] = True
            cost = 1 + rng.random(valid.shape)
            path, g, _ = search(valid, cost, ends)
            ref, expected, _ = scipy_search(valid, cost, ends)
            self.assertEqual(path is None, ref is None)
            self.assertAlmostEqual(g, expected)
            self.assertAlmostEqual(g, search(valid, cost, ends, False)[1])
            if path is not None:
                np.testing.assert_array_equal(path[[0, -1]], ends)
                x, y = path.T
                self.assertTrue(valid[y, x].all() and valid[y[:-1], x[1:]].all()
                                and valid[y[1:], x[:-1]].all())

    def test_same_cell_and_unknown_planner(self):
        grid = np.full((HEIGHT, WIDTH), FREE, np.uint8)
        np.testing.assert_allclose(plan(grid, GOAL, GOAL), [GOAL])
        with self.assertRaises(ValueError):
            plan(grid, GOAL, GOAL, 'unknown')
