from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest

import numpy as np

from navlab_mapping.offline import archived, checked, read_tum, rebuild, save_tum
from navlab_mapping.recorder import write_pcd
from navlab_mapping.saved import read_xyz


class OfflineTest(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.out = self.root / 'out'
        (self.out/'pcd').mkdir(parents=True)
        (self.root/'clouds').mkdir()
        self.ts = [1799999999000000001 + i for i in range(3)]
        self.poses = np.array([[i, 0, 0, 0, 0, 0, 1] for i in range(3)])
        save_tum(self.root/'frontend.tum', self.ts, self.poses)
        meta = dict(status='complete', archive_stride=2, paired=3, received=3,
                    frontend='pointlio', frames=['odom', 'base_link'], bag='test', extrinsic='identity')
        (self.root/'run.json').write_text(json.dumps(meta))
        for t in self.ts[::2]:
            write_pcd(self.root/'clouds'/f'{t}.pcd', 1, [np.zeros(3, '<f4').tobytes()])

    def test_frame_correspondence(self):
        stamps, poses = archived(self.root, self.out, {})
        self.assertEqual(stamps, self.ts[::2])
        self.assertEqual(rebuild(self.out, poses, 0.05, 'map.pcd'), 2)
        np.testing.assert_allclose(read_xyz(self.out/'map.pcd'), [[0, 0, 0], [2, 0, 0]])

    def test_reject_backend_output_as_archive(self):
        path = self.root / 'run.json'
        meta = json.loads(path.read_text())
        del meta['received']
        path.write_text(json.dumps(meta))
        with self.assertRaisesRegex(ValueError, 'frontend run|前端结果'):
            archived(self.root, self.out, {})

    def test_reject_corrupt_archive(self):
        (self.root/'clouds'/f'{self.ts[2]}.pcd').write_bytes(b'')
        with self.assertRaises(ValueError):
            archived(self.root, self.out, {})

    def test_reject_duplicate_and_invalid_poses(self):
        path = self.out/'duplicate.tum'
        save_tum(path, self.ts[:1]*3, self.poses)
        with self.assertRaises(ValueError):
            read_tum(path)
        for bad in (np.zeros((1, 7)), np.full((1, 7), np.nan), self.poses):
            with self.assertRaises(ValueError):
                checked(bad, 1)
