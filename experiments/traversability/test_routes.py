"""Small synthetic controls. No GPU, native library, map or bag required."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from routes import Dfki, Pct


class RouteTests(unittest.TestCase):
    def test_layer_selection_never_replaces_floor(self):
        p = Pct.__new__(Pct)
        p.r, p.limit = .1, 20
        p.offset = np.array([0,0])
        p.center = np.zeros(2)
        p.z = np.array([np.nan, .8, 2.2, 2.2, 3.8])[:,None,None]
        p.cost = np.array([0., 1., 30., 10., 50.])[:,None,None]
        self.assertEqual(p.select((0.,0.,2.2)), (3,0,0))
        self.assertEqual(p.select((0.,0.,0.)), 'missing')
        self.assertEqual(p.select((0.,0.,3.8)), 'blocked')
        self.assertEqual(p.select((-.1,0.,.8)), 'outside')

    def test_single_unmeasured_seed(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'graph.txt'
            path.write_text('0 0 0 3.78 0\n')
            self.assertEqual(Dfki(path,.1).select((0.,0.,3.78)), 'blocked')

    def test_graph_uses_only_full_directed_connections(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'graph.txt'
            path.write_text('0 0 0 0 1 1\n1 .1 0 0 1 2\n2 .2 0 0 8 3\n3 .3 0 0 1\n')
            p = Dfki(path,.1)
            self.assertEqual(len(p.route(0,1)[0]), 2)
            self.assertIsNone(p.route(1,0)[0])
            self.assertIsNone(p.route(0,3)[0])
