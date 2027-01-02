import unittest

import numpy as np

from tower import Tracker


class TowerTest(unittest.TestCase):
    def test_stacked_floors_and_lost_pose(self):
        path = np.array([[0., 0., 0.], [1., 0., .1], [1., 0., 1.], [0., 0., 1.]])
        track = Tracker(path)
        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        cmd, _, done = track.command(pose)
        self.assertFalse(done)
        self.assertGreater(cmd[2], 0.)
        self.assertLessEqual(np.linalg.norm(cmd[:3]), .80)
        pose[2] = 1.
        with self.assertRaises(ValueError):
            track.command(pose)

    def test_progress_and_arrival(self):
        track = Tracker(np.array([[0., 0., 0.], [.5, 0., 0.], [1., 0., 0.]]))
        for x in [.4, .3, .65, .97]:
            before = track.progress
            cmd, err, done = track.command(np.array([x, 0., 0., 0., 0., 0., 1.]))
            self.assertGreaterEqual(track.progress, before)
            self.assertAlmostEqual(err, 0.)
        self.assertTrue(done)
        np.testing.assert_array_equal(cmd, np.zeros(4))


class TowerPluginsTest(unittest.TestCase):
    def test_tracking_gradient_keeps_reference_and_blocked_cells(self):
        from tower_plugins import tracking_cost

        grid = np.zeros((6, 8), dtype=np.uint8)
        np.testing.assert_array_equal(tracking_cost(grid, .1), grid)
        grid[:, 0] = 254
        grid[0, :3] = [253, 254, 255]
        grid[-1, 2] = 110
        original = grid.copy()
        cost = tracking_cost(grid, .1)
        np.testing.assert_array_equal(grid, original)
        np.testing.assert_array_equal(cost >= 253, grid >= 253)
        np.testing.assert_array_equal(cost[0, :3], [253, 254, 255])
        np.testing.assert_array_equal(cost[4, :4], [254, 120, 60, 0])
        self.assertEqual(cost[-1, 2], 110)
        self.assertEqual(cost.dtype, np.uint8)

    def test_local_cost_does_not_merge_stacked_surfaces(self):
        from types import SimpleNamespace
        from tower_plugins import section_cost
        z = np.zeros((2, 4, 5))
        z[1] = 1.5
        p = SimpleNamespace(z=z, cost=np.zeros_like(z), valid=np.ones_like(z, dtype=bool),
                            offset=np.array([1, 2]), r=.1, center=np.zeros(2))
        p.valid[0, 1, 2] = False
        p.valid[1, 2, 2] = False
        section = np.array([[0., 0., 0.], [.1, 0., 0.]])
        np.testing.assert_array_equal(section_cost(p, section)[2, 1:3], [254, 0])
        np.testing.assert_array_equal(section_cost(p, section+[0, 0, 1.5])[2, 1:3], [0, 254])
        self.assertTrue(np.all(section_cost(p, section+[0, 0, .7]) == 254))

    def test_lio_velocity_and_approach(self):
        from tower_plugins import measured_speed, approach
        from scipy.spatial.transform import Rotation
        q = Rotation.from_euler('z', np.pi/2).as_quat()
        before = np.r_[0., 0., 0., q]
        after = np.r_[.01, .04, .005, q]
        np.testing.assert_allclose(measured_speed((0, before), (100000000, after)), [.4, -.1, 0.])
        self.assertIsNone(measured_speed((0, before), (0, after)))
        self.assertIsNone(measured_speed((0, before), (300000000, after)))
        np.testing.assert_allclose(approach(.3, .4, .1), [.051, .068])
        np.testing.assert_allclose(approach(.3, .4, 1.), [.3, .4])

    def test_smoother_validates_endpoints_and_sweep(self):
        from types import SimpleNamespace
        from scipy.spatial import cKDTree
        from tower_plugins import checked_smooth, Body
        raw = np.array([[0., 0., 0.], [.5, 0., .1], [1., 0., .2]])
        xy = raw[:, :2].copy()
        xy[1, 1] = .3
        p = SimpleNamespace(origin=np.array([-.5, -.5]), r=.1)
        costs = np.zeros((22, 22))
        tree = cKDTree([[.5, .7, .4]])
        path, blend, gap = checked_smooth(raw, xy, p, costs, tree, Body())
        self.assertEqual(blend, .5)
        self.assertGreater(gap, .50)
        np.testing.assert_array_equal(path[:, 2], raw[:, 2])
        with self.assertRaises(ValueError):
            checked_smooth(raw, xy+.1, p, costs, tree, Body())
        with self.assertRaises(ValueError):
            checked_smooth(raw, xy, p, costs+254, tree, Body())

    def test_matched_planar_control_and_lift(self):
        from unittest.mock import Mock
        from tower_plugins import TowerPlugins

        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        tracker = Tracker(np.array([[0., 0., 0.], [1., 0., .2], [2., 0., .4]]))
        original, _, _ = tracker.command(pose)
        self.assertGreater(original[0], .65)
        runner = TowerPlugins.__new__(TowerPlugins)
        runner.path = tracker.path
        runner.controller = None
        runner.timing = []
        runner.active = 0
        before = tracker.progress
        cmd = runner.command(pose, (0., 0., 0.), 1, tracker)
        self.assertEqual(tracker.progress, before)
        self.assertAlmostEqual(cmd[0], .65)
        self.assertAlmostEqual(cmd[2], 2.5*.4*.65*.2/np.sqrt(1.04))
        runner.controller = Mock()
        runner.controller.command.return_value = (.75, 0., 0.)
        np.testing.assert_allclose(runner.command(pose, (.1, 0., 0.), 2, tracker), cmd)
        runner.controller.command.assert_called_once_with((0., 0., 0.), (.1, 0., 0.), 2)

    def test_matched_yaw_cap_and_approach(self):
        from tower_plugins import TowerPlugins

        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        tracker = Tracker(np.array([[0., 0., 0.], [0., .5, 0.], [0., 1., 0.]]))
        runner = TowerPlugins.__new__(TowerPlugins)
        runner.controller = None
        runner.path, runner.timing = tracker.path, []
        tracker.project(pose)
        cmd = runner.command(pose, (0., 0., 0.), 1, tracker)
        self.assertAlmostEqual(cmd[3], .65)
        for y in [.5, .9]:
            pose[1] = y
            tracker.project(pose)
        pose[5:] = [np.sqrt(.5), np.sqrt(.5)]
        cmd = runner.command(pose, (0., 0., 0.), 2, tracker)
        self.assertAlmostEqual(cmd[0], .085)
        self.assertAlmostEqual(cmd[3], 0.)
