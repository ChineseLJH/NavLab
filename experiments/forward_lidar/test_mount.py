"""Mounting tests in a sourced ROS workspace. No live simulation required."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from sensor_msgs.msg import PointCloud2, PointField

from points import to_body
from record import prepare, route_complete
from mounting import add_mount
from route import flight_route, north_route
from presets import PRESETS


class MountTests(unittest.TestCase):
    def test_route_completion(self):
        self.assertFalse(route_complete('Reached waypoint 1/7'))
        self.assertTrue(route_complete('[navlab:route_complete] All waypoints reached.'))
        self.assertTrue(route_complete('[navlab:route_complete] 停车。'))
        self.assertTrue(route_complete('全部航点完成，停车。终点误差 0.01 m'))

    def test_mount_options(self):
        import argparse
        parser = argparse.ArgumentParser()
        add_mount(parser)
        for args, angle in [([], 180), (['--pitch-deg', '90'], 90), (['--inverted'], 180), (['--pitch-deg','30'], 30),
                            (['--pitch-deg','45'], 45)]:
            self.assertEqual(parser.parse_args(args).pitch_deg, angle)

    def test_mount_height_and_legacy_route(self):
        sim = Path(__file__).resolve().parents[2]/'src/navlab_simulation'
        world = ET.parse(sim/'worlds/building_full.sdf')
        pose, = [e.findtext('pose') for e in world.findall('world/include')
                 if e.findtext('uri') == 'model://lidar_platform']
        south = yaml.safe_load((sim/'config/waypoints.yaml').read_text())['waypoints']
        north = np.array(north_route('ascent')['waypoints'])
        legacy = np.array(north_route('ascent', .70)['waypoints'])
        np.testing.assert_equal(np.fromstring(pose, sep=' ')[:3], [-26, 6, .50])
        np.testing.assert_equal(north[0], south[0][:3])
        np.testing.assert_equal(north[-1, 2], 4.94)
        np.testing.assert_equal(south[-1][2], 4.94)
        np.testing.assert_equal(north[:, :2], legacy[:, :2])
        np.testing.assert_allclose(legacy[:, 2]-north[:, 2], .20)
        np.testing.assert_equal(north[::-1], north_route('descent')['waypoints'])
        with TemporaryDirectory() as tmp:
            for direction, height, expected in [('descent', .5, 4.94), ('ascent', .7, .70)]:
                prepare(Path(tmp), direction, height_m=height)
                scene = ET.parse(Path(tmp)/'scene.sdf')
                pose = scene.findtext(".//model[@name='lidar_platform']/pose")
                self.assertEqual(float(pose.split()[2]), expected)

    def test_all_presets_generate_the_documented_scene_and_route(self):
        manual = (Path(__file__).resolve().parents[2]/'docs/recording.md').read_text()
        self.assertEqual(len(set(p.name for p in PRESETS.values())), len(PRESETS))
        with TemporaryDirectory() as tmp:
            directory = Path(tmp)
            for key, preset in PRESETS.items():
                with self.subTest(key=key):
                    self.assertIn(key, manual)
                    self.assertTrue(preset.name.endswith('_noisy'))
                    prepare(directory, **preset._asdict())
                    route = yaml.safe_load((directory/'route.yaml').read_text())['waypoints']
                    scene = ET.parse(directory/'scene.sdf')
                    model = scene.find(".//model[@name='lidar_platform']")
                    pose = np.fromstring(model.findtext("pose"), sep=' ')
                    sensor = model.findtext("link/sensor[@name='lidar']/pose")
                    self.assertAlmostEqual(float(sensor.split()[4]), np.radians(preset.pitch_deg))
                    np.testing.assert_equal(pose[:3], route[0])
                    if preset.direction == 'descent':
                        route.reverse()
                    self.assertEqual(route[0], [-26, 6, preset.height_m])
                    if preset.direction == 'short':
                        self.assertEqual(len(route), 7)
                        self.assertEqual(route[-1], [-11, -5.5, .7])
                    else:
                        expected = {'north': 43, 'south': 49, 'north_survey': 53, 'north_loops': 59}
                        self.assertEqual(len(route), expected[preset.route_name])
                        self.assertAlmostEqual(route[-1][2], preset.height_m + 4.44)

    def test_survey_only_changes_two_landings(self):
        preset = PRESETS['north_survey_50']
        original = PRESETS['north_inverted_50']
        self.assertEqual(preset[1:], original[1:])
        old = north_route('ascent', .50)['waypoints']
        new = flight_route(preset.route_name, preset.direction, preset.height_m)['waypoints']
        self.assertEqual(new[:17], old[:17])
        self.assertEqual(new[24:35], old[18:29])
        self.assertEqual(new[39:], old[29:])
        self.assertEqual({p[2] for p in new[17:24]}, {1.96})
        self.assertEqual({p[2] for p in new[35:39]}, {3.46})

    def test_loops_keep_approach_stairs_and_stop_in_fourth_floor_hall(self):
        preset = PRESETS['north_loops_50']
        self.assertEqual(preset[1:], PRESETS['north_survey_50'][1:])
        route = flight_route(preset.route_name, preset.direction, preset.height_m)
        self.assertFalse(route['loop'])
        points = route['waypoints']
        survey = flight_route('north_survey', 'ascent', .50)['waypoints']
        self.assertEqual(points[:15], survey[:15])
        self.assertEqual(points.count([8.7, -4.5, 1.96]), 1)
        self.assertEqual(points[17], points[30])
        self.assertEqual({p[2] for p in points[17:31]}, {1.96})
        # Same west-side passage and stair connections as the survey route.
        self.assertEqual(points[33:51], survey[29:47])
        # Use the 04 top-floor path at this preset's mounting height.
        south = flight_route('south', 'ascent', preset.height_m)['waypoints']
        self.assertEqual(points[51:], south[-8:])
        self.assertEqual(points[-1], [14.5, 0, 4.94])

    def test_default_model_matches_inverted_recording(self):
        sim = Path(__file__).resolve().parents[2]/'src/navlab_simulation'
        original = ET.parse(sim/'models/lidar_platform/model.sdf').find('model')
        with TemporaryDirectory() as tmp:
            prepare(Path(tmp), 'ascent')
            north = ET.parse(Path(tmp)/'scene.sdf').find(".//model[@name='lidar_platform']")
            for model in (original, north):
                sensor = model.find("link/sensor[@name='lidar']")
                self.assertEqual(len(sensor.findall('pose')), 1)
                self.assertEqual(sensor.findtext('gz_frame_id'), 'forward_sensor')
                np.testing.assert_allclose(np.fromstring(sensor.findtext('pose'), sep=' '),
                                           [0, 0, 0, 0, np.pi, 0])
                housing = model.findtext("link/visual[@name='housing']/pose")
                np.testing.assert_allclose(np.fromstring(housing, sep=' '),
                                           [0, 0, .06, 0, np.pi, 0], atol=1e-12)

    def test_missing_range_does_not_turn_into_finite_xyz(self):
        for angle in [30, 45]:
            msg = PointCloud2(height=1, width=2, point_step=12, row_step=24)
            msg.header.frame_id = 'forward_sensor'
            msg.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                          for i, k in enumerate('xyz')]
            msg.data = np.array([[np.inf, 1., -np.inf], [1., 0., 0.]], dtype='<f4').tobytes()
            with np.errstate(invalid='raise'):
                result = to_body(msg, angle)
            out = np.frombuffer(result.data, '<f4').reshape(-1, 3)
            np.testing.assert_array_equal(np.isfinite(out).all(1), [False, True])
            np.testing.assert_allclose(np.linalg.norm(out[1]), 1., atol=1e-6)

    def test_organized_cloud_with_padding(self):
        for angle, expected in [(0, [1., 2., 3.]), (90, [3., 2., -1.]), (180, [-1., 2., -3.]),
                                (30, [2.3660254, 2., 2.0980762]), (45, [2.8284271, 2., 1.4142136])]:
            msg = PointCloud2(height=2, width=1, point_step=16, row_step=20)
            msg.header.frame_id = 'forward_sensor'
            msg.header.stamp.sec = 10
            msg.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                          for i, k in enumerate('xyz')]
            data = np.array([[1, 2, 3, 4, 5], [-1, -2, -3, 6, 7]], dtype='<f4')
            msg.data = data.tobytes()
            result = to_body(msg, angle)
            self.assertEqual(result.header.frame_id, 'lidar_link')
            self.assertEqual(result.header.stamp.sec, 10)
            data[0, :3] = expected
            data[1, :3] = -np.array(expected)
            np.testing.assert_allclose(np.frombuffer(result.data, '<f4'), data.ravel(), atol=1e-6)
            with self.assertRaises(ValueError):
                to_body(result, angle)

    def test_scene_rotates_only_sensor_and_housing(self):
        with TemporaryDirectory() as tmp:
            work = Path(tmp)
            for angle in (90, 180, 30, 45):
                pitch = np.radians(angle)
                prepare(work, 'ascent', angle)
                model = ET.parse(work/'scene.sdf').find(".//model[@name='lidar_platform']")
                pose = model.findtext("link/sensor[@name='lidar']/pose")
                np.testing.assert_allclose(np.fromstring(pose, sep=' '), [0, 0, 0, 0, pitch, 0])
                position = np.fromstring(model.findtext("link/visual[@name='housing']/pose"), sep=' ')
                np.testing.assert_allclose(position, [-.06*np.sin(pitch), 0, -.06*np.cos(pitch),
                                                      0, pitch, 0], atol=1e-12)
                if angle == 90:
                    original = model.findtext('pose')
                self.assertEqual(model.findtext('pose'), original)
