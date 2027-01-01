"""Synthetic PCT grids. No native A* or GPU required."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from auto_floors import Body, floors, query, screen_top


def grid(heights):
    z = np.broadcast_to(np.array(heights, dtype=float)[:, None, None], (len(heights), 40, 40))
    return SimpleNamespace(z=z, cost=np.zeros_like(z), limit=20, r=.1, body=Body(),
                           offset=np.array([20, 20]), center=np.zeros(2))


class AutoFloorTests(unittest.TestCase):
    def test_shifted_repeated_and_blocked_surfaces(self):
        p = grid([-4.8, -4.8, -3.2, -1., .1, np.nan])
        p.cost[3] = 50
        p.cost[4, :25] = 50
        levels = floors(p)
        self.assertEqual([f['z_m'] for f in levels], [-4.8, -3.2])
        self.assertAlmostEqual(levels[0]['area_m2'], 16.)
        self.assertEqual(levels[0]['target_m'][:2], levels[1]['target_m'][:2])
        p.cost[:] = 50
        self.assertEqual(floors(p), [])

    def test_top_needs_evidence_when_stacked(self):
        p = grid([0., 1.5, 3.])
        levels = floors(p)
        observed = np.array([[0., 0., 3.]])
        kept, review = screen_top(p, levels, observed)
        self.assertEqual(len(kept), 2)
        self.assertEqual(review[0]['z_m'], 3.)
        self.assertEqual(len(screen_top(p, levels, observed + [0., 0., 1.])[0]), 3)
        self.assertEqual(len(screen_top(p, levels[:1], observed[:0])[0]), 1)

    def test_rejects_disconnected_and_excess_step_paths(self):
        p = grid([0., 2.])
        p.select = Mock(side_effect=[(0, 1, 1), (1, 1, 1)])
        p.route = Mock(side_effect=[(None, 0.), (np.array([[0., 0., 2.], [0., 0., 0.]]), 0.)])
        with TemporaryDirectory() as tmp:
            rows = query(p, floors(p), Path(tmp))
            self.assertEqual(rows['1to2']['status'], 'no_valid_path')
            self.assertEqual(rows['2to1']['status'], 'excess_step')
            self.assertFalse(list(Path(tmp).iterdir()))
