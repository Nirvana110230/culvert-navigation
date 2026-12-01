"""Run R3.3 and R3.4 on the same causal P1 frozen scan windows."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/r33'))
from probe_windows import pose, xyz_pcd, PlaceEvidence, WallAtlas, MapWorkers
from probe_windows import entry_configuration, R33State, Gates, NS
from r34_state import R34State
from r34_submap import ScanWindow


WINDOWS = {
    'main_weak': (300., 326., 'warm'),
    'axial_384': (380., 389., 'warm'),
    'north': (440.699, 450.199, 'warm'),
    'upper_loss': (462., 487., 'warm'),
    'upper_cold': (477., 500., 'cold'),
    'upper_competition': (530., 536., 'warm'),
    'main_repeat': (684., 691., 'warm'),
    'south': (846., 854., 'warm'),
    'south_axis': (1158., 1173., 'warm'),
}


def seed_state(state, e, start):
    stamp = e['stamp_ns']
    local = np.asarray(e['local'])
    correction = np.asarray(e['T_map_W'])
    state.note_pair(stamp, local, (stamp-start)/NS)
    state.last_trusted = dict(stamp=stamp, local=local, correction=correction, pose=correction@local,
                              id=e['candidate_id'], place_id=e['place_id'], odometry=state.motion[0])
    state.last_valid, state.valid_wall = stamp, (e['measurement_clock_ns']-start)/NS
    state.longitudinal_uncertainty = next((c.get('longitudinal_uncertainty_m', 0.)
                                          for c in e['candidates'] if c['id'] == e['candidate_id']), 0.)
    if start-stamp < .85*NS:
        state.trusted = state.last_trusted
        state.state, state.reason = 'TRACKING', e['reason']
    else:
        state.worker_stopped('enter_after_loss')


def exercise(a, worker, plan, rows, geometry, atlas, frames, accepted, stop, name, lo, hi, mode, revision):
    state = revision(Gates(validity_s=1.05, max_age_s=.65, group_max_age_s=1.02))
    state.atlas = atlas
    binding = rows[0]['binding']
    state.bind(plan['primary'], binding['generation'], rows, 'livo_lidar', 'gicp', mode)
    history = ScanWindow(a.horizon)
    start = a.site_ns + round((lo - (3. if mode == 'warm' else 0.))*NS)
    seed = next(e for e in reversed(accepted) if e['measurement_clock_ns'] < start)
    seed_state(state, seed, start)
    if mode == 'cold':
        state.worker_stopped('cold_search')
    ready = -5.
    for frame in frames:
        stamp = int(frame['stamp_ns'])
        field = (stamp-a.site_ns)/NS
        elapsed = (stamp-start)/NS
        if field > hi:
            break
        if elapsed < -a.horizon:
            continue
        xyz = xyz_pcd(a.run/'freeze'/frame['pcd'])
        local = pose(frame)
        if state.motion and stamp <= state.motion[-1]['stamp']:
            continue
        state.note_pair(stamp, local, elapsed)
        history.add(stamp, local, xyz, state.motion[-1]['chain'])
        if elapsed < max(0., ready):
            continue
        state.tick(stamp, elapsed)
        if state.trusted:
            propagated = state.trusted['correction'] @ local
            reason = state.check_propagation(geometry.guard(xyz, propagated))
            if reason:
                state.worker_stopped(reason)
        search = state.state != 'TRACKING'
        predictions = {k: p.tolist() for k, p in state.predictions(local).items()}
        if not predictions:
            continue
        now = time.monotonic()
        budget = (1.15 if search else .52)
        ctx = dict(geometry=geometry, atlas=atlas, backend='gicp', threads=2, radius=8., budget_ms=520.,
                   source_frame='livo_lidar', path=None, guard_revision=0, predictions=predictions,
                   local=local, stamp=stamp, points=xyz[::max(1, (len(xyz)+11999)//12000)], primary=binding,
                   bindings={k: binding for k in predictions}, global_search=search and state.trial is None,
                   search=search, submitted_state=state.state, deadline=now + budget, watchdog=now+budget+.25)
        if isinstance(state, R34State):
            state.submap_request(history, ctx, elapsed)
        replies, fingerprint, evidence = worker.match(ctx, stop)
        age = time.monotonic()-now
        ready = elapsed + age
        if age > min(budget, state.result_max_age(search)):
            state.no_result('match_timeout' if age > budget else 'stale_stamp', stamp)
            out = state.snapshot()
        else:
            out = state.observe_checked(ctx, replies, fingerprint, dict(evidence, guard_revision=0),
                                        stamp + round(age*NS), ready)
        print(json.dumps(dict(window=name, mode=mode, variant=revision.__name__, elapsed_ms=1000*age,
                              field_s=field, scored=field >= lo, stamp_ns=stamp,
                              stage_ms=evidence['timing_ms'], search=search, channel=evidence['channel'],
                              parallel_fine=evidence['parallel_fine'],
                              submap=evidence['submap'],
                              **{k: out[k] for k in ('state','reason','accepted','candidates','T_map_source')})),
              flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('run', 'manifest', 'prior', 'server', 'atlas'):
        p.add_argument(key, type=Path)
    p.add_argument('prior_sha')
    p.add_argument('site_ns', type=int)
    p.add_argument('--horizon', type=float, default=1.65)
    p.add_argument('--window', choices=WINDOWS, action='append')
    p.add_argument('--variant', choices=('both', 'r33', 'r34'), default='both')
    p.add_argument('--parallel-search', action='store_true')
    a = p.parse_args()
    spec = json.loads((a.run/'entry_used.json').read_text())
    cfg = dict(map_id=spec['map_id'], version=spec['map_version'], sha256=spec['map_sha256'],
               cue_id='frozen-window', entries=spec['entries'])
    plan = entry_configuration(a.manifest, json.dumps(cfg))
    with (a.run/'freeze/frames.csv').open() as f:
        frames = list(csv.DictReader(f))
    with (a.run/'localization.jsonl').open() as f:
        accepted = [event for line in f if (event := json.loads(line))['accepted'] and event['kind'] == 'match']
    meta = plan['primary']
    geometry = PlaceEvidence(meta['path'], meta['sha256'], a.prior, a.prior_sha, np.asarray(spec['T_I_L']))
    atlas = WallAtlas(a.atlas, meta['sha256'])
    stop = threading.Event()
    worker = MapWorkers(str(a.server), restartable=True, parallel_search=a.parallel_search)
    variants = {'both': (R33State, R34State), 'r33': (R33State,), 'r34': (R34State,)}
    try:
        binding = next(iter(worker.load(plan, stop, time.monotonic()+30).values()))
        rows = [dict(r, binding=binding) for r in plan['entries']]
        for name in a.window or WINDOWS:
            for state in variants[a.variant]:
                exercise(a, worker, plan, rows, geometry, atlas, frames, accepted, stop, name, *WINDOWS[name], state)
    finally:
        worker.close()


if __name__ == '__main__':
    main()
