import unittest

import numpy as np

from replay import evaluate, rotation
from summarize import stats, summarize


class ApproachTests(unittest.TestCase):
    def test_confirm_at_third_hit_excluding_crossing(self):
        rows = [dict(t=i*.1, match=m, world=[], gap=6-i)
                for i, m in enumerate([False, True, True, True, False, True, True])]
        result = stats(rows)
        self.assertAlmostEqual(result['lead_s'], .3)
        self.assertEqual(result['pre_matches'], 4)
        self.assertEqual(result['post_matches'], 1)
        rows[1]['match'] = False
        self.assertIsNone(stats(rows)['lead_s'])
        with self.assertRaises(ValueError):
            stats(rows[:2]+rows[3:])

    def test_current_and_archived_methods(self):
        rows = []
        for method in ('default', 'adapted', 'navlab'):
            rows.extend(dict(method=method, mode=mode, name=name, t=i*.1,
                             gap=1-i, match=False, world=[], ms=1.)
                        for mode in ('one', 'ten', 'map')
                        for name in ('12', '23', '34') for i in range(2))
            if method == 'adapted':
                current = summarize(rows)
                self.assertEqual(set(current), {'default', 'adapted'})
        archived = summarize(rows)
        self.assertIn('navlab', archived)
        self.assertEqual(archived['adapted'], current['adapted'])

    def test_one_floor_above_does_not_match(self):
        pose = np.array([21.8, -4., 2.16, 0., 0., np.sqrt(.5), np.sqrt(.5)])
        centers = np.array([[.6, 0., -.56], [1.47, 0., -.43], [2.34, 0., -.29]])
        gap, hit, _ = evaluate([centers], pose, '23')
        self.assertTrue(hit)
        self.assertAlmostEqual(gap, .551)
        self.assertFalse(evaluate([centers], pose, '34')[1])
        np.testing.assert_allclose(rotation(pose).T @ rotation(pose), np.eye(3), atol=1e-10)
