"""Exercise the public host entry point without running a ROS job."""
import ast
from collections import Counter
import gettext
import os
from pathlib import Path
from string import Formatter
import subprocess
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[3]
ENTRY = ROOT / 'navlab.sh'


class LanguageTest(unittest.TestCase):
    def cli(self, *args, stdin='', status=0, **env):
        options = dict(os.environ, NAVLAB_LANG='', LC_ALL='', LC_MESSAGES='', LANG='C')
        options.update(env)
        result = subprocess.run([ENTRY, *args], env=options, input=stdin, text=True,
                                capture_output=True, timeout=15)
        self.assertEqual(result.returncode, status, result.stderr)
        return result.stdout + result.stderr

    def test_precedence(self):
        self.assertIn('Mapping', self.cli(stdin='0\n'))
        self.assertIn('建图', self.cli(stdin='0\n', LANG='zh_CN.UTF-8'))
        self.assertIn('Mapping', self.cli(stdin='0\n', LC_ALL='C', LANG='zh_CN.UTF-8'))
        self.assertIn('建图', self.cli(stdin='0\n', NAVLAB_LANG='zh', LC_ALL='C'))
        self.assertIn('Mapping', self.cli('--lang', 'en', stdin='0\n', NAVLAB_LANG='zh'))
        self.assertIn('建图', self.cli('--lang=zh', stdin='0\n', NAVLAB_LANG='en'))
        for args in [('--lang',), ('--lang', 'fr'), ('--lang=',)]:
            self.assertIn('en|zh', self.cli(*args, status=2))

    def test_menu_and_commands(self):
        for lang, ready, error, preview in [('en', 'Start simulation', 'Map not found', 'Input'),
                                            ('zh', '自动启动仿真', '找不到地图', '数据源')]:
            def run(*args, **kwargs):
                return self.cli('--lang', lang, *args, **kwargs)

            menu = run(stdin='6\n1\n5\n2\nn\n0\n')
            self.assertIn(ready, menu)
            self.assertIn('building_full_north_inverted_h50cm_ascent_noisy', menu)
            self.assertIn(error, run('maps', 'check', 'missing_cli_test/v001', status=1))
            self.assertIn(preview, run('mapping', '--sim', '--frontend', 'pointlio', '--dry-run'))
            self.assertIn('building_full_south_upright_short_noisy',
                          run('record-preset', 'south_short', '--dry-run'))
            for command in ['', 'maps', 'mapping', 'record-preset', 'prepare-scene', 'localize', 'floors']:
                output = run(*command.split(), '--help')
                self.assertEqual(any('一' <= c <= '龥' for c in output), lang == 'zh', command)

    @unittest.skipIf(Path('/.dockerenv').exists() and Path('/opt/ros/jazzy/setup.bash').exists(),
                     'The ROS container runs commands directly')
    def test_menu_forwards_language_to_docker(self):
        with TemporaryDirectory() as temp:
            docker = Path(temp) / 'docker'
            docker.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
            docker.chmod(0o755)
            for lang in ('en', 'zh'):
                result = self.cli('--lang', lang, stdin='1\n5\n2\ny\n',
                                  PATH=temp + os.pathsep + os.environ['PATH'])
                self.assertIn('NAVLAB_LANG=' + lang, result.splitlines())
                self.assertEqual(result.splitlines()[-2:], ['record-preset', 'north_inverted_50'])

    def test_catalog_coverage_and_format_fields(self):
        package = ROOT / 'src/navlab_mapping/navlab_mapping'
        with (package / 'zh.mo').open('rb') as stream:
            translate = gettext.GNUTranslations(stream).gettext

        def fields(message):
            return Counter((name, spec, conversion) for _, name, spec, conversion
                           in Formatter().parse(message) if name is not None)

        for base in ['src/navlab_bringup/scripts', 'src/navlab_mapping/navlab_mapping',
                     'src/navlab_simulation/scripts', 'experiments/forward_lidar',
                     'src/navlab_localization/benchmark']:
            for path in (ROOT / base).glob('*.py'):
                for node in ast.walk(ast.parse(path.read_text())):
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'tr':
                        source = ast.literal_eval(node.args[0])
                        translated = translate(source)
                        self.assertNotEqual(translated, source, path)
                        self.assertEqual(fields(source), fields(translated), source)
