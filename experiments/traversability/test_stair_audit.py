"""CPU checks for the 04 audit. No map files or ROS required."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from stair_audit import cells, echoes
from stair_costs import layer_ids


class StairAuditTests(unittest.TestCase):
    def test_missing_and_discontinuous_neighbors(self):
        z = np.array([[[1., 1., 1., 1., np.nan]], [[1., 1., 1., 1., np.nan]]])
        raw = np.array([[[50., 50., 50., 50., 0.]], [[50., 50., 50., 1., 0.]]])
        trace = dict(z=z, raw=raw, inflated=np.full_like(z,50.),
                     ceiling=z+np.array([.3,1.,1.,1.,1.]),
                     grad=np.broadcast_to([0.,1e12,.24**2,0.,0.], z.shape))
        r = cells(trace, np.s_[:], 1.)
        self.assertEqual((r['observed'],r['before'],r['after']), (4,1,0))
        self.assertEqual((r['gap'],r['unknown_neighbor'],r['high_neighbor']), (1,1,1))

    def test_scan_direction_and_empty_probe(self):
        origin = np.array([[0,0,0],[0,0,2]])
        shots = np.array([[0.,0.,.95,1.],[0.,0.,1.,2.]])
        for z, count in [(1.,1), (3.,0)]:
            r = echoes(shots, np.array([1.,2.]),origin,Rotation.identity(2),0,0,z)
            self.assertEqual(r['from_below'],count)
            self.assertEqual(r['returns'],2*count)

    def test_match_retained_layers(self):
        layers = np.array([[[1., -1e6]], [[1., 2.]], [[2., 2.]]])
        self.assertEqual(layer_ids(layers, np.array([[[1.,np.nan]],[[2.,2.]]])), [0,2])
        with self.assertRaises(ValueError):
            layer_ids(layers, np.array([[[3.,3.]]]))
