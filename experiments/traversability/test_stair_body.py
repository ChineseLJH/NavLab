import unittest
import numpy as np

from footprint import Body
from stair_body import clearance, disk_extrema, middle_gap, support_height


class StairBodyTest(unittest.TestCase):
    def test_tread_and_ceiling_inside_disk(self):
        tri = np.array([[[-2., -2., .14], [2., -2., .14], [0., 2., .14]]])
        path = np.array([[0., 0., 0.], [.01, 0., 0.]])
        floor = np.concatenate([tri, tri+[0., 0., .8]])
        np.testing.assert_allclose(clearance(floor, path, Body())[0, :2], [.03, .24])
        np.testing.assert_allclose(support_height(floor, path), [.14, .14])
        raised = tri+[0., 0., .1]
        self.assertAlmostEqual(clearance(raised, path, Body())[0, 0], -.07)

    def test_circle_extrema_and_miss(self):
        tri = np.array([[[-2., -2., -2.], [2., -2., 2.], [0., 2., 0.]]])
        lo, hi = disk_extrema(np.concatenate([tri, tri+[3., 0., 0.]]), .3)
        np.testing.assert_allclose(lo, [-.3, np.inf])
        np.testing.assert_allclose(hi, [.3, -np.inf])

    def test_wall_crossed_between_endpoints(self):
        wall = np.array([[[0., -1., 0.], [0., 1., 0.], [0., 0., 1.2]]])
        path = np.array([[-1., 0., 0.], [1., 0., 0.]])
        body = Body()
        self.assertEqual(clearance(wall, path, body)[0, 2], 1.)
        self.assertAlmostEqual(middle_gap(wall, path, body)[0], -.3)
        path = np.array([[.41, -.1, 0.], [.41, .1, 0.]])
        self.assertAlmostEqual(middle_gap(wall, path, body)[0], .11)
        np.testing.assert_array_equal(clearance(wall, path, body)[0, 2:], [0., 1.])
        path[:, 0] = .30
        self.assertEqual(clearance(wall, path, body)[0, 2], 1.)

    def test_leading_edge_before_centre(self):
        tri = np.array([[[.2, -.6, .25], [.2, .6, .25], [1., 0., .25]]])
        path = np.array([[0., 0., 0.], [.01, 0., .01]])
        np.testing.assert_allclose(support_height(tri, path), [0., 0.])
        self.assertAlmostEqual(clearance(tri, path, Body())[0, 0], -.08)
