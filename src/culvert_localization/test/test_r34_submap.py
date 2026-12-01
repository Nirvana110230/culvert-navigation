"""Regression fixtures for causal geometry and independently counted observations."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from r34_submap import ScanWindow, build_submap
from r34_state import PlaceTracks
from localization_state import Gates, NS


def pose(x):
    t = np.eye(4)
    t[0, 3] = x
    return t


class SubmapTest(unittest.TestCase):
    def test_frame_transform_and_current_scan_exclusion(self):
        rng = np.random.default_rng(9)
        scene = rng.uniform([1., -4., -1.], [8., 4., 2.], (5000, 3))
        window = ScanWindow(1.6)
        for i in range(5):
            x = i*.32
            window.add(NS + i*NS//4, pose(x), scene - [x, 0., 0.], 0)
        ref = NS + 4*NS//4
        frames = window.history(ref, 0)
        train, held, quality = build_submap(frames, ref, pose(1.28), scene - [1.28, 0., 0.])
        train, history_holdout = train
        self.assertGreater(len(train), len(held))
        self.assertGreater(len(history_holdout), 50)
        self.assertTrue(all(t < ref for t in quality['fit_stamps_ns']))
        self.assertEqual(len(quality['fit_stamps_ns']), len(frames))
        from scipy.spatial import cKDTree
        self.assertLess(cKDTree(scene).query(train + [1.28, 0., 0.])[0].max(), 1e-5)
        self.assertEqual(window.history(ref, 1), ())

    def test_deformed_history_rejected(self):
        rng = np.random.default_rng(2)
        scene = rng.uniform([1., -3., -1.], [8., 3., 2.], (3000, 3))
        window = ScanWindow(1.6)
        window.add(NS, pose(0.), scene, 0)
        window.add(2*NS, pose(.6), scene + [0., 12., 0.], 0)
        train, _, quality = build_submap(window.history(3*NS//2, 0), 3*NS//2, pose(.32), scene)
        self.assertIsNone(train)
        train, _, quality = build_submap(window.history(2*NS+NS//3, 0), 2*NS+NS//3, pose(.9), scene)
        self.assertIsNone(train)
        self.assertEqual(quality['quality'], 'inconsistent_history')

    def test_competing_tracks_need_fresh_discriminating_views(self):
        tracks = PlaceTracks(Gates())
        def row(name, x, stamp, margin):
            return dict(id=name, place_id='fixed', local=pose(x), pose=pose(x + (10 if name == 'b' else 0)),
                        correction=pose(10 if name == 'b' else 0), stamp=stamp, odometry={'chain': 0},
                        brief={'fresh_margin_m': margin, 'held_cost_m': .05})
        for i in range(3):
            stamp = NS + i*NS//2
            chosen, confirmed = tracks.update([row('a', i*.15, stamp, .001),
                                               row('b', i*.15, stamp, -.001)], stamp, i*.5)
            self.assertFalse(confirmed)
        tracks.clear()
        for i in range(3):
            stamp = NS + i*NS//2
            chosen, confirmed = tracks.update([row('a', i*.15, stamp, .022),
                                               row('b', i*.15, stamp, -.022)], stamp, i*.5)
            self.assertEqual(confirmed, i == 2)
        self.assertEqual(chosen['id'], 'a')
        _, confirmed = tracks.update([row('a', .3, stamp, .022)], stamp, 1.)
        self.assertFalse(confirmed)


if __name__ == '__main__':
    unittest.main()
