"""Check interface names in the tables without importing ROS or native libraries."""
import ast
from pathlib import Path
import re
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / 'src'
LOCALIZATION = SRC / 'navlab_localization'


def table_names(path):
    rows = (line for line in path.read_text().splitlines() if line.startswith('|'))
    return set(re.findall(r'`([^`\n]+)`', '\n'.join(rows)))


def registry_keys(path, name):
    for stmt in ast.parse(path.read_text()).body:
        if isinstance(stmt, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in stmt.targets):
            return {ast.literal_eval(key) for key in stmt.value.keys}
    raise AssertionError(f'Cannot find {name} in {path}')


def literals(path, positions):
    for call in ast.walk(ast.parse(path.read_text())):
        if not isinstance(call, ast.Call):
            continue
        name = getattr(call.func, 'attr', None) or getattr(call.func, 'id', None)
        if name in positions and len(call.args) > positions[name]:
            value = call.args[positions[name]]
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                yield value.value


class ModuleIOTest(unittest.TestCase):
    io = table_names(ROOT / 'docs/module_io.md')
    localization = table_names(ROOT / 'docs/localization_interfaces.md')

    def test_topics_and_services(self):
        positions = dict(create_publisher=1, create_subscription=1, create_client=1,
                         create_service=1, Subscriber=2)
        config = SRC / 'navlab_simulation/config'
        names = {entry['ros_topic_name'] for file in ('bridge.yaml', 'platform.yaml')
                 for entry in yaml.safe_load((config / file).read_text())}
        for path in SRC.glob('navlab_*/scripts/*.py'):
            names.update(literals(path, positions))
        self.assertFalse(names - self.io, f'Add ROS names to docs/module_io.md: {names - self.io}')
        node = LOCALIZATION / 'scripts/localization_node.py'
        keys = set(literals(node, dict(positions, declare_parameter=0)))
        self.assertFalse(keys - self.localization, f'Update localization_interfaces.md: {keys - self.localization}')

    def test_algorithms(self):
        package = LOCALIZATION / 'navlab_localization'
        names = registry_keys(package / 'frontends.py', 'FRONTENDS')
        names.update(registry_keys(SRC / 'navlab_bringup/scripts/mapping.py', 'BACKENDS'))
        names.update(registry_keys(SRC / 'navlab_bringup/scripts/mapping.py', 'FUSION'))
        methods = registry_keys(package / 'registration.py', 'METHODS')
        missing = (names | methods) - self.io
        self.assertFalse(missing, f'Add algorithms to docs/module_io.md: {missing}')
        config = yaml.safe_load((LOCALIZATION / 'config/registration.yaml').read_text())
        self.assertEqual(set(config), methods | {'common'})
        search = yaml.safe_load((LOCALIZATION / 'config/bbs.yaml').read_text())
        self.assertIn('3d_bbs', self.io)
        keys = methods.union(*config.values(), search)
        self.assertFalse(keys - self.localization, f'Update localization_interfaces.md: {keys - self.localization}')
