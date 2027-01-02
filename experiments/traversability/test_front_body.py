from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from front_body import BODY, from_center, geometry, rectangle_extrema, scan_gaps, swept_check


def pose(x=0., pitch=0.):
    return np.r_[0., x, 0., .5, Rotation.from_euler('y', pitch).as_quat()]


class FrontBodyTest(unittest.TestCase):
    def test_front_edge_and_housing(self):
        np.testing.assert_allclose(np.add(BODY.center, BODY.half), [0., .15, .2])
        np.testing.assert_allclose(np.subtract(BODY.center, BODY.half), [-.60, -.15, -.33])
        sdf = Path(__file__).resolve().parents[2]/'src/navlab_simulation/models/lidar_platform/model.sdf'
        part = ET.parse(sdf).find(".//visual[@name='housing']")
        z = float(part.findtext('pose').split()[2])
        cyl = part.find('geometry/cylinder')
        half = float(cyl.findtext('length'))/2
        np.testing.assert_allclose([BODY.housing_radius, BODY.housing_bottom, BODY.housing_top],
                                   [float(cyl.findtext('radius')), z-half, z+half])

    def test_preserve_center_and_derive_optical_pose(self):
        origins = np.stack([pose(), pose(1., .2)])
        front = from_center(origins)
        np.testing.assert_allclose(front[0, 1:4], [.30, 0., .50])
        center = front[:, 1:4]+Rotation.from_quat(front[:, 4:]).apply(BODY.center)
        np.testing.assert_allclose(center, origins[:, 1:4]+[0, 0, -.065])

    def test_clip_large_triangle_vertical_edge_and_miss(self):
        tri = np.array([[[-3., -2., -3.], [3., -2., 3.], [0., 2., 0.]],
                        [[.3, -.4, -.2], [.3, .4, -.2], [.3, 0., .4]]])
        lo, hi = rectangle_extrema(np.vstack([tri, tri+[4., 0., 0.]]), np.array([.3, .15]))
        np.testing.assert_allclose(lo, [-.3, -.2, np.inf, np.inf])
        np.testing.assert_allclose(hi, [.3, .4, -np.inf, -np.inf])

    def test_tilt_lowers_tail(self):
        a = -.2
        rows = geometry(np.empty((0, 3, 3)), np.stack([pose(), pose(pitch=a)]))
        np.testing.assert_allclose(rows[:, 0], [.17, (.5+.6*np.sin(a))/np.cos(a)-.33])

    def test_protrusion_and_wall_distance(self):
        wall = np.array([[[.04, -2., 0.], [.04, 2., 0.], [.04, 0., 2.]]])
        result = geometry(wall, pose()[None])[0]
        self.assertAlmostEqual(result[2], .04)
        self.assertAlmostEqual(result[5], -.005)
        wall[:, :, 0] = .24
        self.assertEqual(swept_check(wall, np.stack([pose(), pose(.02)]))[-1]['uncertain'], 0)

    def test_motion_across_thin_obstacle(self):
        # The tiny tip crosses the side near the front corner only between poses.
        obstacle = np.array([[[.01, .149, .32], [.011, .149, .32], [.01, .149, .33]]])
        poses = np.stack([pose(), pose(.04)])
        poses[1, 2] = -.003
        self.assertTrue((geometry(obstacle, poses) > 0.).all())
        self.assertGreater(swept_check(obstacle, poses)[-1]['uncertain'], 0)

    def test_occlusion_mask_applies_at_acquisition(self):
        past = (np.zeros(3), np.eye(3), np.array([[.40, 0., -.35]]), np.array([True]))
        now = (np.array([.5, 0., 0.]), np.eye(3), np.array([[-.2, 0., -.50]]), np.array([False]))
        np.testing.assert_allclose(scan_gaps([past, now]), [.17, np.nan, .02, .02, .02, .02])
