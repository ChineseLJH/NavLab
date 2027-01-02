"""Use synthetic runs to test the workspace CLI and the saved-map reader together."""
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from navlab_mapping.catalog import check, export_map, resolve_map, runs
from navlab_mapping.recorder import write_pcd
from navlab_mapping.saved import read_map, saved_frame


class CatalogTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.maps = self.root / 'maps'
        self.run = self.root / 'data/batch/raw/pointlio/123'
        self.run.mkdir(parents=True)
        self.meta = dict(source='bag', status='complete', frontend='pointlio',
                         bag='bags/example', map_voxel=0.05, paired=2, received=2,
                         initializing=1, expected=3, points=2, frames=['odom', 'base_link'])
        self.save()
        self.xyz = np.array([[1, 2, 3], [-2, 1, 0]], dtype='<f4')
        write_pcd(self.run / 'map.pcd', 2, [self.xyz.tobytes()])
        (self.run / 'frontend.tum').write_text('1 1 2 3 0 0 0 1\n2 -2 1 0 0 0 0 1\n')

    def save(self, **changes):
        self.meta.update(changes)
        (self.run / 'run.json').write_text(json.dumps(self.meta))

    def test_versions_and_independent_copy(self):
        v1 = export_map(self.run, '一号楼', self.maps)
        v2 = export_map(self.run, '一号楼', self.maps)
        self.assertEqual(v1, resolve_map('一号楼/v001', self.maps))
        self.assertEqual(v2, resolve_map('一号楼', self.maps))
        self.assertEqual(v2.name, 'v002')
        (self.run / 'map.pcd').unlink()
        self.assertEqual(saved_frame(v1), 'map')
        np.testing.assert_array_equal(read_map(v1), self.xyz)
        info = check(v1)
        self.assertEqual(info['source_frame'], 'odom')
        self.assertEqual(info['bounds_m'], [[-2, 1, 0], [1, 2, 3]])
        self.assertEqual(info['floors'], [])
        self.assertEqual(info['navigation_grids'], [])
        (v1 / 'map.pcd').write_bytes(b'bad map')
        with self.assertRaisesRegex(ValueError, '校验失败|Verification failed'):
            check(v1)
        check(v2)

    def test_backend_requires_optimized_trajectory(self):
        self.save(backend='rtabmap', map_frame='map')
        with self.assertRaises(FileNotFoundError):
            export_map(self.run, 'demo', self.maps)
        (self.run / 'frontend.tum').rename(self.run / 'optimized.tum')
        dest = export_map(self.run, 'demo', self.maps)
        self.assertEqual(dest.name, 'v001')
        self.assertEqual(check(dest)['trajectory'], 'optimized.tum')

    def test_bad_input_never_publishes(self):
        for name in ('../escape', '/absolute', 'foo/v001', ''):
            with self.assertRaises(ValueError):
                export_map(self.run, name, self.maps)
        for changes in (dict(expected=4), dict(expected=3, points=1),
                        dict(points=2, status='incomplete'), dict(status='interrupted')):
            self.save(**changes)
            with self.assertRaises(ValueError):
                export_map(self.run, 'demo', self.maps, allow_partial=True)
        self.save(status='complete')
        (self.run / 'frontend.tum').write_text('1 0 0 0 0 0 0 1\n')
        with self.assertRaises(ValueError):
            export_map(self.run, 'demo', self.maps)
        self.assertFalse(list(self.maps.glob('*/*')))

    def test_partial_requires_opt_in(self):
        for status, source in [('limited', 'bag'), ('interrupted', 'sim')]:
            self.save(status=status, source=source)
            with self.assertRaisesRegex(ValueError, 'allow-partial'):
                export_map(self.run, 'demo', self.maps)
            check(export_map(self.run, 'demo', self.maps, allow_partial=True))

    def test_nested_discovery_and_cli(self):
        export_map(self.run, 'copy', self.root / 'data/inputs')
        self.assertEqual(runs(self.root / 'data'), [(self.run, self.meta)])
        script = Path(__file__).resolve().parents[2] / 'navlab_bringup/scripts/mapping_menu.py'

        def cli(*args, stdin=''):
            return subprocess.run(['python3', str(script), *args], cwd=self.root,
                                  input=stdin, text=True, capture_output=True, check=True).stdout

        self.assertIn('pointlio', cli('runs', 'example', 'pointlio'))
        self.assertIn('demo/v001', cli(stdin='4\n1\n/example\n1\n2\ndemo\nq\n'))
        self.assertIn('demo/v001', cli('list'))
        self.assertIn('odom → map', cli('info', 'demo'))
        self.assertRegex(cli('check', 'demo/v001'), '校验通过|Verification passed')
        self.assertIn('demo/v002', cli('export', str(self.run), 'demo'))


if __name__ == '__main__':
    unittest.main()
