"""Check the release and recovery contracts that differ from R3.4."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from localization_state import Gates, NS
from r35_state import DIRECTIONAL, R35State


def pose(x, y=0.):
    t = np.eye(4)
    t[:2, 3] = x, y
    return t


def row(t, x, innovation=0., transverse=0., chain=0, peer=.03):
    stamp = round(t*NS)
    local = pose(x)
    return dict(stamp=stamp, local=local, pose=pose(x+innovation, transverse),
                correction=pose(innovation, transverse), id='pose_0', place_id='fixed_prior',
                odometry=dict(chain=chain, path=x, local=local, stamp=stamp), brief=dict(
                    axis_yaw_in_map_deg=0., corridor_resolved=True, weak_axes=[], held_cost_m=.033,
                    projected_cost_m=.031, projected_hit20=.98, held_along_margin_m=.013,
                    held_near_along_margin_m=.013, held_peer_margin_m=peer))


class R35Test(unittest.TestCase):
    def setUp(self):
        self.state = R35State(Gates(validity_s=1.05))
        self.start = row(1., 0.)
        self.state.last_clock, self.state.last_wall = NS, 1.
        self.state._accept(self.start, 1., 'confirmed')

    def test_axial_innovation_projects_with_fresh_evidence(self):
        trial = row(1.3, .20, .143, .004)
        self.state.last_clock, self.state.last_wall = trial['stamp'], 1.3
        snapshot = self.state._follow(trial, self.start, True, 1.3)
        report = self.state.reporting(snapshot)
        self.assertTrue(report['accepted'])
        self.assertTrue(report['directional_valid'])
        self.assertFalse(report['localization_valid'])
        self.assertIsNone(report['valid_until_ns'])
        self.assertEqual(report['full_observation_stamp_ns'], NS)
        self.assertAlmostEqual(trial['pose'][0, 3], .20)
        self.assertAlmostEqual(trial['pose'][1, 3], .004)

    def test_axial_projection_requires_current_geometric_support(self):
        trial = row(1.3, .20, .143, .004)
        trial['brief']['projected_cost_m'] = .05
        snapshot = self.state._follow(trial, self.start, True, 1.3)
        self.assertFalse(snapshot['accepted'])
        self.assertEqual(snapshot['reason'], 'local_motion_disagreement')
        self.assertTrue(self.state.same_place_blocked)

    def test_directional_pose_cannot_renew_full_budget(self):
        prev = row(6.9, .4)
        self.state._accept(prev, 6.9, DIRECTIONAL)
        self.state.motion.append(prev['odometry'])
        self.assertFalse(self.state.lease_expired(round(6.95*NS), 6.95))
        self.assertTrue(self.state.lease_expired(7*NS, 7.))
        self.assertEqual(self.state.last_full['stamp'], NS)

    def test_two_independent_nearby_fixes_restore_same_place_after_timing_miss(self):
        self.state.worker_stopped('observation_expired')
        for t, x in ((2.15, .68), (2.65, .96)):
            trial = row(t, x, .04)
            self.state.motion.append(trial['odometry'])
            self.assertTrue(self.state.same_place_request(trial['stamp'], t))
            snapshot = self.state.select_checked([trial], trial['local'], trial['odometry'],
                                                 trial['stamp'], t, False, {'same_place': True})
            if t < 2.5:
                self.assertEqual(snapshot['reason'], 'confirming_same_place')
                self.state.reject('stale_stamp')
                self.assertIsNotNone(self.state.same_place_vote)
            else:
                self.assertEqual(snapshot['reason'], 'confirmed_same_place')
                self.assertTrue(self.state.reporting(snapshot)['localization_valid'])

    def test_same_place_recovery_requires_current_chain_and_beats_competitor(self):
        self.state.worker_stopped('observation_expired')
        wrong = row(2.2, .70, chain=1)
        self.state.motion.append(wrong['odometry'])
        self.assertFalse(self.state.same_place_request(wrong['stamp'], 2.2))
        ambiguous = row(2.3, .73, peer=.002)
        snapshot = self.state.select_checked([ambiguous], ambiguous['local'], ambiguous['odometry'],
                                             ambiguous['stamp'], 2.3, False, {'same_place': True})
        self.assertFalse(snapshot['accepted'])
        self.assertEqual(snapshot['reason'], 'same_place_not_independently_supported')


if __name__ == '__main__':
    unittest.main()
