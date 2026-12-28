import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from navlab_perception.analyze import run
from navlab_perception.ground import load_ground
from navlab_perception.terrain import analyze, CLASSES


def strip(heights):
    i, j = np.meshgrid(np.arange(len(heights)), np.arange(12))
    return np.column_stack(((i.ravel()-10+.5)*.1, (j.ravel()+.5)*.1, np.array(heights)[i.ravel()]))


def measure(points):
    return analyze(points, np.ones(len(points), dtype=bool))


class TerrainTests(unittest.TestCase):
    def test_stacked_surfaces_and_hole(self):
        base = strip([0.]*20)
        p = np.vstack([base, base + [0., 0., 1.5]])
        p = p[abs(p[:, 0]) > .2]
        d, flights = measure(p)
        self.assertEqual(len(d['z']), len(p))
        self.assertTrue(np.all(abs(d['x']) > .2))
        self.assertFalse(flights)
        self.assertEqual(set(d['z']), {0., 1.5})
        self.assertFalse(np.any(d['jump_m'] > 0))

    def test_inclined_plane(self):
        p = strip(.02*np.arange(30))
        d, flights = measure(p)
        self.assertFalse(flights)
        inside = np.isfinite(d['slope_deg'])
        self.assertTrue(inside.any())
        np.testing.assert_allclose(d['slope_deg'][inside], np.degrees(np.arctan(.2)))
        self.assertTrue(np.all(d['kind'][inside] == CLASSES.index('slope')))
        np.testing.assert_allclose(d['roughness_m'][inside], 0, atol=1e-8)

    def test_treads_override_ground_and_preserve_labels(self):
        p = strip(np.repeat([0., .15, .30, .45], 6))
        before = p.copy()
        d, flights = measure(p)
        np.testing.assert_array_equal(p, before)
        self.assertEqual(len(flights), 1)
        np.testing.assert_allclose(flights[0]['rises_m'], [.15]*3)
        self.assertTrue(np.all(d['kind'][d['stair_id'] > 0] == CLASSES.index('stairs')))
        self.assertTrue(np.all(d['ground_fraction'] == 1.))
        unlabeled, none = analyze(p, np.zeros(len(p), dtype=bool))
        self.assertFalse(none)
        np.testing.assert_array_equal(d['z'], unlabeled['z'])
        self.assertNotIn(CLASSES.index('flat'), unlabeled['kind'])

    def test_one_step_or_missing_tread(self):
        d, flights = measure(strip(np.repeat([0., .15], 6)))
        self.assertFalse(flights)
        self.assertIn(CLASSES.index('edge'), d['kind'])
        p = strip(np.repeat([0., .15, .30, .45], 6))
        self.assertFalse(measure(p[p[:, 2] != .15])[1])

    def test_vertical_line_and_sparse_points_are_unknown(self):
        p = np.column_stack((np.zeros(20), np.zeros(20), np.arange(20)*.02))
        d, flights = measure(np.vstack((p, [-3., 0., .1])))
        self.assertFalse(flights)
        self.assertEqual(d['count'].sum(), 21)
        self.assertTrue(np.isnan(d['roughness_m']).all())
        self.assertFalse(d['kind'].any())

    def test_bad_input(self):
        for p, m in [([[0., 0., np.nan]], [True]), ([[0., 0., 0.]], [1]), ([[0., 0., 0.]], [])]:
            with self.assertRaises(ValueError):
                analyze(np.array(p), np.array(m))

    @patch('navlab_perception.ground.read_map')
    @patch('navlab_perception.ground.check')
    def test_label_contract(self, check, read):
        points = strip([0.]*10)
        read.return_value = points
        check.return_value = dict(sha256={'map.pcd': 'v'}, id='test/v001', paired=5)
        labels = points[:, 0] < -.5
        digest = hashlib.sha256(np.packbits(labels)).hexdigest()
        result = dict(mask_sha256=digest, ground=int(labels.sum()))
        report = dict(schema='navlab.ground.v1', frame='map', method='view',
                      map='test/v001', files={'map.pcd': 'v'}, points=len(points),
                      sources_sha256='source', results=dict(view=result))
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            info = folder / 'summary.json'
            info.write_text(json.dumps(report))
            np.savez(folder / 'masks.npz', view=labels)
            run(folder, folder, folder / 'out')
            with self.assertRaises(FileExistsError):
                run(folder, folder, folder / 'out')
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'pcl')
            np.savez(folder / 'masks.npz', view=labels[::-1])
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'view')
            info.write_text(json.dumps(dict(report, schema='invalid')))
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'view')
