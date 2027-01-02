import contextlib
import io
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from control_options import parse_options
from plugins import load_adapter


class ControlOptionsTest(unittest.TestCase):
    def check_mode(self, tower, options, controller, smooth):
        args = parse_options(tower=tower, argv=['output', *options])
        self.assertEqual((args.controller, args.smooth), (controller, smooth))

    def test_default_and_comparison(self):
        for tower in (True, False):
            self.check_mode(tower, [], 'mppi', True)
            self.check_mode(tower, ['--controller', 'mppi'], 'mppi', True)
            self.check_mode(tower, ['--controller', 'lookahead'], 'lookahead', True)
            self.check_mode(tower, ['--controller', 'lookahead', '--no-smooth'], 'lookahead', False)
        self.assertEqual(parse_options(tower=False, argv=['output']).planner, 'astar')
        self.check_mode(False, ['--no-smooth'], 'mppi', False)

    def test_replay_never_resmooths(self):
        replay = ['--replay-plans', 'plans.json']
        self.check_mode(False, replay, 'mppi', False)
        self.check_mode(False, replay + ['--controller', 'lookahead'], 'lookahead', False)

    def test_legacy_switches(self):
        self.check_mode(False, ['--mppi'], 'mppi', False)
        self.check_mode(False, ['--mppi', '--smooth'], 'mppi', True)
        self.check_mode(True, ['--nav2'], 'mppi', True)
        self.assertFalse(parse_options(tower=True, argv=['out']).legacy_costs)
        self.assertTrue(parse_options(tower=True, argv=['out', '--legacy-costs']).legacy_costs)
        self.check_mode(True, ['--smooth-lookahead'], 'lookahead', True)

    def test_invalid_combinations(self):
        for tower, options in [
            (True, ['--no-smooth']),
            (True, ['--legacy-costs', '--controller', 'lookahead']),
            (True, ['--smooth-lookahead', '--no-smooth']),
            (True, ['--nav2', '--smooth-lookahead']),
            (False, ['--mppi', '--controller', 'lookahead']),
            (False, ['--smooth', '--no-smooth']),
            (False, ['--replay-plans', 'plans.json', '--smooth']),
            (False, ['--replay-plans', 'plans.json', '--baseline']),
            (False, ['--controller', 'lookahead', '--no-smooth', '--nav2-params', 'params.yaml']),
        ]:
            with self.subTest(options=options), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    parse_options(tower=tower, argv=['output', *options])
                self.assertEqual(error.exception.code, 2)

    def test_missing_extension_never_falls_back(self):
        with patch.dict('sys.modules', nav2_trial=SimpleNamespace()):
            with self.assertRaisesRegex(ImportError, 'closed_loop.sh'):
                load_adapter()
