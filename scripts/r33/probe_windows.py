"""Run frozen observations on ARM64 before attempting the full P1 replay."""
import argparse
import csv
import json
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/culvert_localization/scripts'))
from corridor_geometry import WallAtlas
from localization_io import map_request
from localization_state import Gates, NS
from place_evidence import PlaceEvidence, xyz_pcd
from r3_workers import MapWorkers, entry_configuration
from r33_state import R33State


def pose(row):
    p = np.eye(4)
    p[:3, 3] = [float(row[k]) for k in ('tx', 'ty', 'tz')]
    p[:3, :3] = Rotation.from_quat([float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')]).as_matrix()
    return p


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run', 'manifest', 'prior', 'server'):
        parser.add_argument(key, type=Path)
    parser.add_argument('prior_sha')
    parser.add_argument('--window', action='append', help='select one or more named fault windows')
    parser.add_argument('--realtime-admission', action='store_true', help='apply actual processing-time deadline and freshness')
    a = parser.parse_args()
    spec = json.loads((a.run / 'entry_used.json').read_text())
    cfg = dict(map_id=spec['map_id'], version=spec['map_version'], sha256=spec['map_sha256'],
               cue_id='frozen-window', entries=spec['entries'])
    plan = entry_configuration(str(a.manifest), json.dumps(cfg))
    meta = map_request(str(a.manifest))
    extrinsic = np.array(spec['T_I_L'])
    stop = threading.Event()
    worker = MapWorkers(str(a.server), restartable=True)
    geometry = PlaceEvidence(meta['path'], meta['sha256'], a.prior, a.prior_sha, extrinsic)
    atlas = WallAtlas(ROOT / 'configs/corridor03_wall_axes.npz', meta['sha256'])
    with (a.run / 'freeze/frames.csv').open() as f:
        frames = list(csv.DictReader(f))
    with (a.run / 'localization.jsonl').open() as f:
        events = [json.loads(l) for l in f]
    opening = next(e for e in events if e['kind'] == 'initial')
    origin = opening['stamp_ns']
    correction = np.array(opening['initial']) @ np.linalg.inv(np.array(opening['local']))
    base = dict(geometry=geometry, atlas=atlas, backend='gicp', threads=2, radius=8.,
                budget_ms=520., source_frame='livo_lidar', path=None, guard_revision=0)
    try:
        loaded = worker.load(plan, stop, time.monotonic() + 15)
        binding = next(iter(loaded.values()))
        rows = [dict(r, binding=binding) for r in plan['entries']]
        spans = {'initial': (0., 3.), 'turning': (235., 237.5), 'north': (447., 452.),
                 'upper_stale': (477., 500.),
                 'upper_repeat': (533.5, 537.), 'return_repeat': (689.2, 692.7),
                 'after_timeout': (771., 775.), 'south': (850., 855.), 'lab_return': (1307., 1310.5)}
        for scenario, (lo, hi) in spans.items():
            if a.window and scenario not in a.window:
                continue
            state = R33State(Gates(validity_s=1.05, max_age_s=.6, group_max_age_s=1.02))
            state.atlas = atlas
            state.bind(meta, binding['generation'], rows, 'livo_lidar', 'gicp', cfg['cue_id'])
            state.anchor = np.linalg.inv(np.array(rows[0]['matrix'])) @ correction
            if scenario != 'initial':
                state.worker_stopped('enter_after_loss')
                state.last_trusted = dict(correction=correction, place_id='previous_anchor')
            ready_s = -1.
            for frame in frames:
                stamp = int(frame['stamp_ns'])
                seconds = (stamp - origin) / NS
                if not lo <= seconds <= hi:
                    continue
                xyz = xyz_pcd(a.run/'freeze'/frame['pcd'])
                local = pose(frame)
                state.note_pair(stamp, local, seconds)
                if a.realtime_admission and seconds <= ready_s:
                    continue
                state.tick(stamp, seconds)
                tracking = state.state == 'TRACKING'
                predictions = state.predictions(local)
                ctx = dict(base, predictions={k: p.tolist() for k, p in predictions.items()}, local=local,
                           stamp=stamp, points=xyz, primary=binding, bindings={k: binding for k in predictions},
                           global_search=not tracking and state.trial is None and scenario != 'initial',
                           search=not tracking, submitted_state=state.state)
                now = time.monotonic()
                budget = (.52 if tracking else 1.15) if a.realtime_admission else 1.15
                ctx.update(deadline=now + budget, watchdog=now + 1.65)
                try:
                    replies, fingerprint, evidence = worker.match(ctx, stop)
                except RuntimeError as exc:
                    print(json.dumps(dict(window=scenario, seconds=seconds, elapsed_ms=1000*(time.monotonic()-now),
                                          reason=str(exc), accepted=False, confirmations=0)), flush=True)
                    binding = next(iter(worker.load(plan, stop, time.monotonic()+15, rebuild=True).values()))
                    rows = [dict(r, binding=binding) for r in plan['entries']]
                    state.worker_stopped('probe_worker_reload')
                    state.rebind(meta, binding['generation'], rows, 'livo_lidar', 'gicp', cfg['cue_id'])
                    continue
                elapsed = time.monotonic() - now
                age = elapsed if a.realtime_admission else 0.
                ready_s = seconds + age
                if a.realtime_admission and (age > budget or age > state.result_max_age(not tracking)):
                    state.no_result('match_timeout' if age > budget else 'stale_stamp', stamp)
                    out = state.snapshot()
                else:
                    out = state.observe_checked(ctx, replies, fingerprint, dict(evidence, guard_revision=0),
                                                stamp + round(age*NS), ready_s)
                print(json.dumps(dict(window=scenario, seconds=seconds, elapsed_ms=1000 * elapsed,
                                      stage_ms=evidence.get('timing_ms'),
                                      **{k: out[k] for k in ('state', 'reason', 'confirmations', 'accepted',
                                                             'T_map_source', 'candidates')})), flush=True)
        if a.window:
            return
        # Suspend only the disposable worker owned by this probe.
        child = next(iter(worker.sessions.values())).process
        child.send_signal(signal.SIGSTOP)
        now = time.monotonic()
        trial = dict(ctx, geometry=None, deadline=now + .12, watchdog=now + .15)
        try:
            worker.match(trial, stop)
        except RuntimeError as exc:
            assert str(exc) == 'worker_stopping' and child.poll() is not None
        else:
            raise AssertionError('suspended worker did not time out')
        newer = next(iter(worker.load(plan, stop, time.monotonic() + 15, rebuild=True).values()))
        assert newer['generation'] == binding['generation'] + 1
        print(json.dumps(dict(window='injected_timeout', generation=newer['generation'],
                              previous_generation=binding['generation'], stopped_pid=child.pid)))
    finally:
        worker.close()


if __name__ == '__main__':
    main()
