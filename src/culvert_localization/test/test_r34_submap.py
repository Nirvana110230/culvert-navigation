"""Regression fixtures for causal geometry and independently counted observations."""
from pathlib import Path
import sys
import threading
import time
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from r34_submap import ScanWindow, build_submap
from r34_state import PlaceTracks, R34State
from localization_state import Gates, NS
from place_evidence import voxel_points
from r3_workers import MapWorkers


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

    def test_historical_holdout_does_not_choose_fitting_views(self):
        rng = np.random.default_rng(23)
        scene = rng.uniform([1., -4., -1.], [8., 4., 2.], (5000, 3))
        original, changed = ScanWindow(1.65), ScanWindow(1.65)
        for i in range(4):
            t, x = NS+i*NS//4, i*.32
            raw = scene - [x, 0., 0.]
            other = raw.copy()
            other[::5, 1] += 20.
            original.add(t, pose(x), raw, 0)
            changed.add(t, pose(x), other, 0)
        current = scene - [1.28, 0., 0.]
        # The sentinel moves the historical holdout beyond the range filter.
        # Keep some entries so both submaps still have an audit sample.
        for left, right in zip(original.frames, changed.frames):
            right[2][::10] = left[2][::10]
        orig, _, q1 = build_submap(original.history(2*NS, 0), 2*NS, pose(1.28), current)
        diff, _, q2 = build_submap(changed.history(2*NS, 0), 2*NS, pose(1.28), current)
        np.testing.assert_array_equal(orig[0], diff[0])
        self.assertEqual(q1['fit_stamps_ns'], q2['fit_stamps_ns'])
        self.assertEqual(q1['min_overlap'], q2['min_overlap'])

    def test_stream_gap_clears_candidate_support(self):
        state = R34State(Gates())
        row = dict(id='pose_0', place_id='fixed', local=pose(0.), pose=pose(0.), correction=pose(0.),
                   stamp=NS, odometry={'chain': 0}, brief={'held_cost_m': .05, 'fresh_margin_m': .018})
        state.places.update([row], NS, 1.)
        state.tick(2*NS, 2., stream_ok=False)
        self.assertEqual(state.places.support_stamps(), set())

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

    def test_voxel_keys_keep_original_representatives_and_order(self):
        rng = np.random.default_rng(73)
        pts = rng.uniform(-2, 2, (3800, 3)).astype(np.float32)
        for size, limit in ((.15, 1000), (.22, 420), (.04, 8000)):
            _, first = np.unique(np.floor(pts/size).astype(np.int32), axis=0, return_index=True)
            stride = max(1, (len(first)+limit-1)//limit)
            np.testing.assert_array_equal(voxel_points(pts, size, limit), pts[np.sort(first)[::stride]])

    def test_ambiguous_bridge_updates_continuity_without_voting(self):
        tracks = PlaceTracks(Gates())
        for i, margin in enumerate((.017, .001, .018, .015)):
            t, x = NS+i*NS//2, i*.15
            b = {'fresh_margin_m': margin, 'held_cost_m': .05, 'temporal_voting': i != 1}
            row = dict(id='pose_0', place_id='fixed', local=pose(x), pose=pose(x), correction=pose(0.),
                       stamp=t, odometry={'chain': 0}, brief=b)
            chosen, confirmed = tracks.update([row], t, i*.5)
            self.assertEqual(confirmed, i == 3)
            self.assertNotIn(NS+NS//2, tracks.support_stamps())
        self.assertEqual(chosen['brief']['independent_stamps_ns'], [NS, 2*NS, 5*NS//2])

    def test_only_retained_votes_measure_viewpoint_span(self):
        tracks = PlaceTracks(Gates())
        for i, (x, margin) in enumerate(((0., .001), (.2, .001), (.2, .011), (.2, .013), (.2, .013))):
            t = NS+i*NS//2
            row = dict(id='pose_0', place_id='fixed', local=pose(x), pose=pose(x), correction=pose(0.),
                       stamp=t, odometry={'chain': 0}, brief={'held_cost_m': .05, 'fresh_margin_m': margin})
            chosen, confirmed = tracks.update([row], t, i*.5)
            self.assertFalse(confirmed)
        self.assertEqual(chosen['brief']['independent_view_baseline_m'], 0.)

    def test_unsolved_competitor_blocks_confirmation_until_resolved(self):
        tracks = PlaceTracks(Gates())
        for i in range(4):
            t, x = NS+i*NS//2, i*.16
            def row(offset, margin):
                return dict(id=str(offset), place_id='fixed', local=pose(x), pose=pose(x+offset),
                            correction=pose(offset), stamp=t, odometry={'chain': 0},
                            brief={'held_cost_m': .05, 'fresh_margin_m': margin})
            rows = [row(0., .018)]
            if i != 2:
                rows.append(row(9., -.008 if i < 2 else -.024))
            chosen, confirmed = tracks.update(rows, t, i*.5)
            self.assertEqual(confirmed, i == 3)
            self.assertEqual(chosen['brief']['unresolved_temporal_peers'], int(i == 2))

    def test_parallel_pose_requests_use_independent_native_generations(self):
        barrier = threading.Barrier(2, timeout=2.)
        class Process:
            def __init__(self, generation):
                self.generation = generation

            def transact(self, req):
                barrier.wait()
                return dict(generation=self.generation, initial=req['initial'])

        workers = MapWorkers('unused', restartable=True, parallel_search=True)
        binding = dict(id='map', version='v', sha256='sha', frame='map', generation=8)
        key = ('map', 'v', 'sha', 'map')
        workers.sessions[key] = Process(1)
        workers.native_generations[key] = 1
        workers.secondary, workers.secondary_generation = Process(3), 3
        ctx = dict(predictions={'a': pose(1.).tolist(), 'b': pose(10.).tolist()}, parallel_fine=True,
                   bindings={'a': binding, 'b': binding}, deadline=time.monotonic()+2., watchdog=time.monotonic()+3.,
                   backend='gicp', threads=2, radius=8., budget_ms=520., stamp=NS, local=pose(0.), source_frame='lidar')
        replies = workers._match_candidates(ctx, threading.Event(), Path('source.pcd'))
        self.assertEqual([r['native_generation'] for r in replies.values()], [1, 3])
        self.assertEqual([r['generation'] for r in replies.values()], [8, 8])
        self.assertEqual([r['initial'][0][3] for r in replies.values()], [1., 10.])


if __name__ == '__main__':
    unittest.main()
