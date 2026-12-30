"""CPU-only geometry tests, including the boundary with upstream A*."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial import cKDTree

from footprint import Body, sweep
from routes import Pct


class FootprintTests(unittest.TestCase):
    def planner(self, points, hole=False):
        with TemporaryDirectory() as tmp, patch('routes.ct.CDLL'):
            path = Path(tmp)/'grid.npz'
            z = np.zeros((3, 25, 25))
            z[2] = 2.
            cost = np.zeros_like(z)
            cost[0] = 30.  # layer 0 is a high-cost gateway to layer 1
            if hole:
                z[1, 12, 16] = np.nan
            np.savez(path, resolution=.1, center=np.zeros(2), ground=z, cost=cost)
            return Pct(path, Path('unused.so'), body=Body(), cloud=np.asarray(points))

    def test_unknown_and_grid_border(self):
        p = self.planner([[0, 0, 4.]], hole=True)
        self.assertEqual(p.select((0, 0, 0)), 'blocked')
        self.assertEqual(p.select((0, 0, 2)), (2, 12, 12))
        self.assertEqual(p.select((1., 0, 2)), 'blocked')

    def test_margin_gateway_and_floor_isolation(self):
        p = self.planner([[.5, 0, .5]])
        self.assertEqual(p.select((0, 0, 0)), 'blocked')
        self.assertEqual(p.gates[0, 12, 12], 0)
        self.assertEqual(p.gates[0, 11, 12], 2)
        self.assertEqual(p.select((-.1, 0, 0)), (1, 11, 12))
        self.assertEqual(p.select((0, 0, 2)), (2, 12, 12))
        self.assertIsNone(p.route((1, 12, 12), (1, 11, 12))[0])
        p.search.assert_not_called()

    def test_mid_edge_contact_rejects_result_even_with_free_endpoints(self):
        p = self.planner([[.05, .499, .5]])
        a, b = (1, 12, 12), (1, 13, 12)
        self.assertFalse(p.blocked[a] or p.blocked[b])

        def search(*args):
            args[-3][0] = b
            return 1
        p.search.side_effect = search
        self.assertIsNone(p.route(a, b)[0])

    def test_height_clips_sweep_in_both_directions(self):
        line = np.array([[0., 0., 0.], [1., 0., .1]])
        # Point enters the top of the body at t=.8, after closest XY approach.
        tree = cKDTree([[.2, 0, .78], [.5, 0, .13], [.5, 0, 2.]])
        for path in (line, line[::-1]):
            self.assertAlmostEqual(sweep(path, tree, Body())[0], .6)

    def test_invalid_inputs(self):
        for args in [dict(radius=0), dict(margin=-.1), dict(top=np.inf), dict(bottom=.8)]:
            with self.assertRaises(ValueError):
                Body(**args)
        with self.assertRaises(ValueError):
            self.planner([[np.nan, 0, 1.]])
