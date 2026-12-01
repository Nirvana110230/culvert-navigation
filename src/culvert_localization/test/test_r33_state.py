#!/usr/bin/env python3
"""Regressions for absolute place confirmation and observable-only tracking."""
import unittest

import numpy as np

from test_r3_state import BASE, MAP, entry, pose, reply
from r33_state import R33State


class Decisions(unittest.TestCase):
    def setUp(self):
        self.c = R33State()
        self.c.bind(MAP, 1, [entry()], 'lidar', 'gicp')

    def scan(self, index, *, offset=0., margin=.04, competitor=None, projected=.03, generation=None,
             fingerprint=None, revision=0):
        t = BASE + 330_000_000*index
        local = pose(.07*index)
        self.c.note_pair(t, local, t/1e9)
        seed = pose(offset) @ local if not self.c.trusted else self.c.trusted['correction'] @ local
        result = pose(offset) @ local
        rsp = reply(self.c, 'main', t, str(t), local, result)
        if generation is not None:
            rsp['generation'] = generation
        rsp['quality']['H_xy_scaled_yaw'] = np.diag([.025, .40, .30]).tolist()
        ctx = dict(stamp=t, local=local, submitted_state=self.c.state, guard_revision=0)
        ev = dict(held_count=150, held_cost_m=.03, held_hit20=.97, held_along_margin_m=margin,
                  held_near_along_margin_m=margin, held_peer_margin_m=competitor,
                  projected_hit20=.96, projected_cost_m=projected)
        evidence = dict(solved={'a': seed.tolist()}, verified={'a': ev}, guard_revision=revision)
        return self.c.observe_checked(ctx, {'a': rsp}, fingerprint or str(t), evidence, t, t/1e9)

    def test_new_place_requires_fresh_sequence_and_distinct_geometry(self):
        for i in range(3):
            self.scan(i)
        self.assertTrue(self.c.snapshot()['localization_valid'])
        self.c.worker_stopped('worker_reloading')
        self.c.rebind(MAP, 2, [entry()], 'lidar', 'gicp', 'test')
        self.assertFalse(self.scan(3, offset=24., generation=1)['accepted'])
        self.assertFalse(self.scan(4, offset=24., competitor=.004)['accepted'])
        self.assertEqual(self.scan(5, offset=24., fingerprint='fresh-1')['confirmations'], 1)
        self.assertEqual(self.scan(6, offset=24., fingerprint='fresh-1')['confirmations'], 1)
        self.assertEqual(self.scan(7, offset=24.)['confirmations'], 2)
        out = self.scan(8, offset=24.)
        self.assertTrue(out['accepted'])
        self.assertAlmostEqual(out['T_map_W'][0][3], 24.)
        self.assertFalse(out['navigation_permit'])

    def test_weak_axis_projection_has_to_pass_held_points(self):
        for i in range(3):
            self.scan(i)
        out = self.scan(3, offset=.21, margin=.005)
        self.assertTrue(out['accepted'])
        self.assertAlmostEqual(out['T_map_W'][0][3], 0.)
        out = self.scan(4, offset=.21, margin=.005, projected=.08)
        self.assertFalse(out['localization_valid'])
        self.assertEqual(out['reason'], 'longitudinal_budget_exhausted')

    def test_ambiguous_scan_can_only_bridge_a_consistent_sequence(self):
        self.assertEqual(self.scan(0)['confirmations'], 1)
        out = self.scan(1, competitor=.004)
        self.assertEqual(out['reason'], 'confirming_ambiguous_pair')
        self.assertFalse(out['localization_valid'])
        out = self.scan(2, competitor=.003)
        self.assertFalse(out['accepted'])
        self.assertTrue(self.scan(3)['accepted'])

    def test_stale_tracking_dispatch_cannot_overwrite_guard_failure(self):
        for i in range(3):
            self.scan(i)
        before = self.c.last_valid
        out = self.scan(3, offset=.02, revision=1)
        self.assertFalse(out['accepted'])
        self.assertEqual(self.c.last_valid, before)
        self.assertEqual(out['reason'], 'superseded_tracking_dispatch')

    def test_recover_uses_new_explicit_cue(self):
        for i in range(3):
            self.scan(i)
        self.c.worker_stopped('lost')
        self.c.recover([entry(matrix=pose(12.))], 'new-entry')
        self.assertIsNone(self.c.last_trusted)
        new = self.c.predictions(pose(2.))
        self.assertAlmostEqual(new['main'][0, 3], 12.)

    def test_propagation_checks_a_more_consistent_pose(self):
        self.assertEqual(self.c.check_propagation((150, .08, .94, .051)),
                         'propagation_geometry_disagreement')
        self.assertEqual(self.c.check_propagation((150, .07, .95, .068)), '')
        self.assertEqual(self.c.check_propagation((40, .01, .99, .02)),
                         'propagation_geometry_insufficient')

    def test_lease_expires_on_either_clock_without_more_matches(self):
        for clock in ('measurement', 'wall'):
            self.setUp()
            for i in range(3):
                self.scan(i)
            last = self.c.last_valid
            wall = self.c.valid_wall
            out = self.c.tick(last + (1_260_000_000 if clock=='measurement' else 0),
                              wall + (1.26 if clock=='wall' else 0.))
            self.assertFalse(out['localization_valid'])
            self.assertEqual(out['reason'], 'observation_expired')


if __name__ == '__main__':
    unittest.main()
