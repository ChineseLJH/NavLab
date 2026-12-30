import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from navlab_perception.ground import load_ground


class GroundArchiveTests(unittest.TestCase):
    @patch('navlab_perception.ground.read_map')
    @patch('navlab_perception.ground.check')
    def test_label_contract(self, check, read):
        points = np.array([[-1., 0., 0.], [0., 0., 0.]], dtype=np.float32)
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
            xyz, mask, source = load_ground(folder, folder, 'view')
            np.testing.assert_array_equal(xyz, points)
            np.testing.assert_array_equal(mask, labels)
            self.assertEqual(source['mask_sha256'], digest)
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'pcl')
            np.savez(folder / 'masks.npz', view=labels[::-1])
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'view')
            info.write_text(json.dumps(dict(report, schema='invalid')))
            with self.assertRaises(ValueError):
                load_ground(folder, folder, 'view')
