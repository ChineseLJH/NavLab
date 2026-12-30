"""Local preset and scene checks require neither ROS nor the upstream dataset."""
from contextlib import chdir
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/navlab_simulation/scripts'))
sys.path.insert(0, str(ROOT/'experiments/forward_lidar'))
import prepare_scene
from presets import outputs, PRESETS


class RecordingTest(unittest.TestCase):
    def test_dry_run_and_unknown_name(self):
        cmd = [ROOT/'navlab.sh', 'record-preset', '--dry-run', 'north_inverted_50', 'south_upright_70']
        out = subprocess.check_output(cmd, cwd=ROOT.parent, text=True)
        self.assertIn('bags/building_full_north_inverted_h50cm_ascent_noisy', out)
        self.assertIn('bags/building_full_south_upright_ascent_noisy', out)
        for extra in ('unknown', 'north_inverted_50'):
            result = subprocess.run(cmd + [extra], capture_output=True)
            self.assertEqual(result.returncode, 2)
            self.assertFalse(result.stdout)

    def test_fresh_output_when_either_directory_is_taken(self):
        with TemporaryDirectory() as tmp, chdir(tmp):
            name = PRESETS['south_short'].name
            bag, work = outputs(name)
            self.assertEqual(bag.name, name)
            work.mkdir(parents=True)
            self.assertTrue(outputs(name)[0].name.startswith(name+'_repeat_'))
            work.rmdir()
            bag.parent.mkdir()
            bag.symlink_to('missing')
            self.assertTrue(outputs(name)[1].name.startswith(name+'_repeat_'))

    def test_missing_and_modified_models_are_protected(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)/'legbot'
            with self.assertRaises(FileNotFoundError):
                prepare_scene.prepare(root)
            self.assertFalse(root.exists())
            model = root/'BuildingFull/model.sdf'
            model.parent.mkdir(parents=True)
            model.write_text('custom scene')
            with self.assertRaises(ValueError):
                prepare_scene.prepare(root, source=Path(tmp))
            self.assertEqual(model.read_text(), 'custom scene')
            self.assertFalse((root/'Building.dae').exists())
