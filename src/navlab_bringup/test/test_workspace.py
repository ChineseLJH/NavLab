"""Check the workspace entry point, filenames and documentation without ROS."""
import os
from pathlib import Path
import re
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[3]


class WorkspaceTest(unittest.TestCase):
    def test_project_names(self):
        """Check maintained files only, leaving vendor trees and run archives alone."""
        word = r'[a-z0-9]+(?:_[a-z0-9]+)*'
        roots = [ROOT / 'docs', ROOT / 'experiments', *ROOT.glob('src/navlab_*')]
        for base in roots:
            for folder, dirs, files in os.walk(base):
                dirs[:] = [d for d in dirs if not d.startswith('.') and d != '__pycache__']
                self.assertRegex(Path(folder).name, f'^{word}$', folder)
                for name in files:
                    if name.startswith('.') or name in {'README.md', 'CMakeLists.txt', 'COLCON_IGNORE',
                                                       '__init__.py', '__main__.py'}:
                        continue
                    path = Path(folder) / name
                    with self.subTest(path=path.relative_to(ROOT)):
                        self.assertRegex(name, rf'^{word}(?:\.{word})*$')
                        if path.parent.name == 'launch' and path.suffix == '.py':
                            self.assertTrue(name.endswith('.launch.py'))

    def test_cli_help_and_unexpected_test_arguments(self):
        entry = ROOT / 'navlab.sh'
        help_text = subprocess.check_output([entry, '--help'], text=True)
        self.assertIn('./navlab.sh test', help_text)
        result = subprocess.run([entry, 'test', '--unknown'], text=True, capture_output=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn('Usage:', result.stderr)

    def test_local_commands_from_another_directory(self):
        entry = ROOT / 'navlab.sh'
        for args, expected in [
            (['localize'], '--replay'),
            (['maps', '--help'], 'export'),
            (['floors', '--help'], 'PCT'),
            (['mapping', '--sim', '--frontend', 'pointlio', '--dry-run'], 'realtime'),
        ]:
            with self.subTest(args=args):
                output = subprocess.check_output([entry, *args], cwd=ROOT.parent, text=True)
                self.assertIn(expected, output)
        for args in (['view', 'one', 'two'], ['unknown_frontend']):
            with self.subTest(args=args):
                result = subprocess.run([entry, *args], capture_output=True)
                self.assertEqual(result.returncode, 2)

    def test_shell_entry_points(self):
        scripts = ROOT / 'src/navlab_bringup/scripts'
        for script in [ROOT / 'navlab.sh', *scripts.glob('*.sh')]:
            with self.subTest(script=script.name):
                subprocess.run(['bash', '-n', script], check=True)

    def test_report_index(self):
        reports = ROOT / 'docs/reports'
        index = (reports / 'README.md').read_text()
        for report in reports.glob('*/**/README.md'):
            with self.subTest(report=report.relative_to(reports)):
                self.assertIn(f']({report.relative_to(reports)})', index)

    def test_documented_local_paths(self):
        pages = [ROOT / 'README.md', ROOT / 'README.zh-CN.md', ROOT / 'experiments/README.md']
        pages.extend((ROOT / 'docs').rglob('*.md'))
        pages.extend((ROOT / 'src').glob('*/README.md'))
        for page in pages:
            for href in re.findall(r'\]\(([^\s)]+)\)', page.read_text()):
                path = href.partition('#')[0]
                if path and '://' not in path and not path.startswith('mailto:'):
                    with self.subTest(page=page.relative_to(ROOT), href=href):
                        self.assertTrue((page.parent / path).exists())
