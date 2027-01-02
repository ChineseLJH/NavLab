"""Host-side workflow checks. Never launch Docker or ROS."""
import contextlib
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import mapping
import mapping_menu


class MappingTest(unittest.TestCase):
    def test_preset_menu_confirmation(self):
        for confirm in ('n', 'y'):
            with patch('builtins.input', side_effect=['5', '2', confirm]), \
                    patch.object(mapping_menu, 'launch') as launch, \
                    contextlib.redirect_stdout(io.StringIO()):
                mapping_menu.simulation()
                if confirm == 'y':
                    launch.assert_called_once_with('record-preset', 'north_inverted_50')
                else:
                    launch.assert_not_called()

    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.enterContext(contextlib.chdir(self.tmp.name))
        self.bag = Path('bags/demo')
        self.bag.mkdir(parents=True)
        (self.bag / 'data.mcap').touch()
        self.create_metadata('/lidar/points', '/lidar/imu', '/ground_truth/odom')

    def create_metadata(self, *topics):
        info = dict(storage_identifier='mcap', topics_with_message_count=[
            dict(topic_metadata=dict(name=topic), message_count=679) for topic in topics])
        (self.bag / 'metadata.yaml').write_text(json.dumps(dict(rosbag2_bagfile_information=info)))

    def route(self, frontend, backend='none', refine='none', *args):
        return mapping.plan(mapping.parse(['--bag', 'demo', '--frontend', frontend,
                                           '--backend', backend, '--refine', refine, *args]))

    def test_bag_menu_hides_legacy_directory_aliases(self):
        Path('bags/legacy').symlink_to('demo', target_is_directory=True)
        with patch.object(mapping_menu, 'choose', return_value='bags/demo') as choose:
            mapping_menu.bag()
            choose.assert_called_once_with(mapping.tr('Bag'), ['bags/demo'])

    def test_compatibility_matrix(self):
        for frontend in mapping.FRONTENDS:
            for backend in mapping.BACKENDS:
                for refine in ['none', 'hba']:
                    native = {'glim': 'glim', 'kiss_icp': 'kiss_slam'}.get(frontend)
                    valid = backend == (native or 'rtabmap') or (
                        backend == 'none' and (not native or refine == 'none'))
                    with self.subTest(route=(frontend, backend, refine)):
                        if valid:
                            plan = self.route(frontend, backend, refine)
                            self.assertEqual(plan.bag, self.bag)
                            self.assertFalse(plan.no_eval)
                        else:
                            with self.assertRaises(ValueError):
                                self.route(frontend, backend, refine)

    def test_realtime_and_input_guardrails(self):
        self.create_metadata('/lidar/points')
        self.assertTrue(self.route('kiss_icp').no_eval)
        with self.assertRaisesRegex(ValueError, 'imu'):
            self.route('pointlio')
        for args in ('--sim --frontend dlio --backend rtabmap',
                     '--bag demo --mode realtime --frontend pointlio --refine hba',
                     '--bag demo --frontend glim --backend glim --stride 0',
                     '--sim --frontend fastlio2 --voxel nan'):
            with self.assertRaises(ValueError):
                mapping.plan(mapping.parse(args.split()))
        with self.assertRaisesRegex(ValueError, '55'):
            self.route('kiss_icp', 'kiss_slam', 'hba', '--frames', '50')

    def test_archive_plan_has_no_bag_dependency(self):
        folder = Path('data/original/frontend')
        (folder / 'clouds').mkdir(parents=True)
        (folder / 'frontend.tum').touch()
        meta = dict(frontend='dlio', status='complete', archive_stride=5, map_voxel=0.08,
                    points=3, paired=900, received=900, bag='bags/missing')
        (folder / 'run.json').write_text(json.dumps(meta))
        args = ['--archive', str(folder), '--refine', 'hba']
        plan = mapping.plan(mapping.parse(args))
        self.assertEqual((plan.frontend, plan.stride, plan.voxel), ('dlio', 5, 0.08))
        self.assertTrue(plan.no_eval)
        for extra in (['--stride', '6'], ['--frontend', 'glim'], ['--frames', '3']):
            with self.assertRaises(ValueError):
                mapping.plan(mapping.parse(args + extra))

    def menu(self, answers):
        output = io.StringIO()
        with patch('builtins.input', side_effect=answers), contextlib.redirect_stdout(output), \
                patch.object(mapping_menu, 'launch', side_effect=SystemExit) as launch, \
                patch.object(sys, 'argv', ['mapping_menu.py']), self.assertRaises(SystemExit):
            mapping_menu.main()
        return output.getvalue(), launch.call_args.args

    def test_menu_dispatch_and_advanced_options(self):
        text, args = self.menu(['2', '1', '2', '2', '2', '2', '0.08', '2', '160', 'y', 'n', '1'])
        self.assertIn('RTAB-Map', text)
        self.assertNotIn('KISS-SLAM', text)
        self.assertEqual(args[0], 'mapping')
        plan = mapping.plan(mapping.parse(args[1:]))
        self.assertEqual((plan.frontend, plan.backend, plan.refine), ('pointlio', 'rtabmap', 'hba'))
        self.assertEqual((plan.voxel, plan.stride, plan.frames), (0.08, 2, 160))
        self.assertTrue(plan.rviz and plan.no_eval)

    def test_fusion_menu_and_stride(self):
        for answer, method, stride in [('1', 'first', 10), ('2', 'multiframe', 1), ('3', 'near20', 1)]:
            text, args = self.menu(['2', '1', '2', '1', '1', answer, '1'])
            self.assertRegex(text, '可能误删|may remove stair treads')
            plan = mapping.plan(mapping.parse(args[1:]))
            self.assertEqual((plan.fusion, plan.stride), (method, stride))
        self.assertEqual(list(mapping.FUSION), ['first', 'multiframe', 'near20'])
        self.assertEqual(self.route('pointlio').fusion, 'first')
        for args in ('--sim --frontend pointlio', '--bag demo --frontend glim',
                     '--bag demo --frontend fastlio2 --stride 10',
                     '--bag demo --frontend dlio --refine hba',
                     '--bag demo --frontend pointlio --backend rtabmap'):
            with self.assertRaisesRegex(ValueError, '多帧融合|Multi-frame fusion'):
                mapping.plan(mapping.parse(args.split() + ['--fusion', 'multiframe']))

    def test_fusion_archive_export_and_missing_scan(self):
        import numpy as np
        from navlab_mapping.recorder import write_pcd
        from navlab_mapping.saved import read_xyz

        folder = Path('data/original/frontend')
        scans = folder / 'clouds'
        scans.mkdir(parents=True)
        info = dict(frontend='pointlio', status='complete', archive_stride=1, map_voxel=0.05,
                    points=1, paired=3, received=3, frames=['odom', 'base_link'], bag='bags/demo')
        mapping.write(folder / 'run.json', info)
        track = ''.join(f'{i}.000000001 0 0 0 0 0 0 1\n' for i in range(3))
        (folder / 'frontend.tum').write_text(track)
        for i, x in enumerate([.001, .039, .041]):
            scan = np.array([[x, 0., 0.]], dtype='<f4').tobytes()
            write_pcd(scans / f'{i*10**9+1}.pcd', 1, [scan])
            if i == 0:
                write_pcd(folder / 'map.pcd', 1, [scan])
        _, args = self.menu(['2', '3', '1', '1', '2', '1'])
        plan = mapping.plan(mapping.parse(args[1:]))
        self.assertEqual(plan.fusion, 'multiframe')
        mapping.execute(plan)
        dest, = Path('data/mapping/demo').glob('*/fusion')
        manifest = json.loads((dest.parent / 'run.json').read_text())
        self.assertEqual(manifest['final'], str(dest))
        self.assertEqual((dest / 'frontend.tum').read_text(), track)
        np.testing.assert_allclose(read_xyz(dest / 'map.pcd')[0, 0], .039)
        np.testing.assert_allclose(read_xyz(folder / 'map.pcd')[0, 0], .001)
        exported = mapping_menu.export_map(dest, 'test')
        self.assertEqual(mapping_menu.check(exported)['source']['fusion']['method'], 'multiframe')
        (scans / '1.pcd').unlink()
        with self.assertRaises(FileNotFoundError):
            mapping.execute(plan)
        self.assertEqual(len(list(Path('data/mapping/demo').glob('*/fusion/run.json'))), 1)
        mapping.write(folder / 'run.json', dict(info, archive_stride=2))
        with self.assertRaisesRegex(ValueError, '逐帧|every frame'):
            mapping.plan(mapping.parse([*args[1:], '--stride', '1']))

    def test_menu_native_and_sim(self):
        text, args = self.menu(['2', '1', '5', '2', '1', '1'])
        self.assertIn('KISS-SLAM', text)
        self.assertNotIn('RTAB-Map', text)
        self.assertEqual(mapping.plan(mapping.parse(args[1:])).backend, 'kiss_slam')
        text, args = self.menu(['2', '2', '2', '1', '1'])
        self.assertNotIn('RTAB-Map', text)
        self.assertIn('--sim', args)
        self.assertIn('--rviz', args)

    def test_localization_menu_online_and_replay(self):
        source = Path('data/reference')
        query = Path('data/query')
        source.mkdir(parents=True)
        (source / 'ground_truth.tum').touch()
        info = dict(id='site/v001', source_run=str(source), source={'bag': 'bags/demo'})
        meta = dict(frontend='pointlio', status='complete', frames=['odom', 'base_link'],
                    paired=10, points=20, map_voxel=0.05, archive_stride=4)
        archives = []
        for folder, bag in [(source, 'bags/demo'), (query, 'bags/query')]:
            (folder / 'clouds').mkdir(parents=True)
            (folder / 'ground_truth.tum').touch()
            (folder / 'frontend.tum').touch()
            archives.append((folder, dict(meta, bag=bag)))
        item = (Path('maps/site/v001'), dict(info, schema='navlab.map.v1', source=archives[0][1]))
        with patch.object(mapping_menu, 'entries', return_value=[item]), \
                patch.object(mapping_menu, 'check', return_value=info), \
                patch.object(mapping_menu, 'runs', return_value=archives):
            _, args = self.menu(['5', '1', '1', '', ''])
            self.assertEqual(args[-1], 'method:=gicp')
            self.assertNotIn('initial_map_odom', ' '.join(args))
            _, args = self.menu(['5', '1', '1', '', '2'])
            self.assertEqual(json.loads(args[-1].split(':=')[1]), [0, 0, 0, 0, 0, 0, 1])
            _, args = self.menu(['5', '1', '1', '2', '3', '1 -2 0 0 0 0 1'])
            self.assertEqual(args[:2], ('localize', '--ros-args'))
            self.assertIn('method:=vgicp', args)
            self.assertIn('map_id:=site/v001', args)
            self.assertEqual(json.loads(args[-1].split(':=')[1]), [1, -2, 0, 0, 0, 0, 1])
            _, args = self.menu(['5', '2', '1', '1', '1', ''])
            self.assertEqual(args[:4], ('localize', '--replay', 'site/v001', 'data/query'))
            self.assertEqual(args[5:], ('--init', '3d_bbs', '--stride', '4', '--methods', 'gicp', 'vgicp', 'ndt'))
            _, args = self.menu(['5', '2', '1', '1', '2', '2'])
            self.assertEqual(args[5:], ('--init', 'identity', '--stride', '4', '--methods', 'gicp'))


if __name__ == '__main__':
    unittest.main()
