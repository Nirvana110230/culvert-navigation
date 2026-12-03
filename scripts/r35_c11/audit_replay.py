#!/usr/bin/env python3
"""Audit the recorded clock, accepted fixes and TF contracts of a completed run."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
import math
from pathlib import Path


def rows(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def describe(values):
    ordered = sorted(values)
    if not ordered:
        return None
    return {name: ordered[math.ceil(fraction*len(ordered))-1]
            for name, fraction in (('p50', .50), ('p95', .95), ('p99', .99), ('max', 1.))}


def pose_stamps(path):
    stamp_list = []
    for row in rows(path):
        assert (row['frame'], row['source']) == ('map_gravity', 'livo_lidar')
        assert all(math.isfinite(float(row[k])) for k in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'))
        stamp_list.append(int(row['stamp_ns']))
    assert all(b > a for a, b in zip(stamp_list, stamp_list[1:]))
    return set(stamp_list)


def audit(run):
    assert (run/'completed').is_file()
    playback = json.loads((run/'replay.json').read_text())
    assert playback['eof'] and playback['published'] == playback['stored_counts']
    assert all(playback['dds_acks'].values())
    clock = rows(run/'clock_samples.csv')
    mono = [int(row['observer_monotonic_ns']) for row in clock]
    measure = [int(row['measurement_clock_ns']) for row in clock]
    assert all(b > a for a, b in zip(mono, mono[1:]))
    assert all(b >= a for a, b in zip(measure, measure[1:]))
    p1 = rows(run/'source_states.csv')
    local_stamps = [int(row['stamp_ns']) for row in p1]
    local_times = [int(row['observer_monotonic_ns']) for row in p1]
    assert all(b > a for a, b in zip(local_stamps, local_stamps[1:]))
    lag = [(measure[bisect_right(mono, t)-1]-s)/1e9 for t, s in zip(local_times, local_stamps)
           if mono[0] <= t <= mono[-1]]
    next_frame_ages = [(measure[bisect_right(mono, t)-1]-s)/1e9
                       for t, s in zip(local_times[1:], local_stamps) if mono[0] <= t <= mono[-1]]
    full = pose_stamps(run/'global_trajectory.csv')
    directional = pose_stamps(run/'directional_trajectory.csv')
    assert full.isdisjoint(directional)
    assert full | directional <= set(local_stamps)
    accepted = Counter()
    rejected = Counter()
    ages = {'full': [], 'directional': [], 'rejected': []}
    stages = {}
    sign = {'full': set(), 'directional': set()}
    map_ids = set()
    with (run/'localization.jsonl').open() as stream:
        for line in stream:
            event = json.loads(line)
            if event['kind'] != 'match':
                continue
            map_ids.add((event['map_id'], event['map_version'], event['map_sha256']))
            if event['accepted']:
                kind = event.get('observation_kind', 'full')
                sign[kind].add(event['stamp_ns'])
                accepted[event['reason']] += 1
            else:
                kind = 'rejected'
                rejected[event['reason']] += 1
            ages[kind].append(event['result_age_s'])
            channel = event['channel']
            for field in ('queue_wait_ms', 'pair_wait_ms', 'wall_match_ms', 'end_to_end_ms'):
                stages.setdefault(channel, {}).setdefault(field, []).append(event[field])
    assert full == sign['full'] and directional == sign['directional']
    assert map_ids == {('corridor03_structure_C', 'R3-20261129-v1',
                        'fd40af24e478a4897cca398bb824c555cff79df2557f63dc39dae36634a25fc4')}
    state = rows(run/'published_states.csv')
    assert all(r['navigation_permit'] == 'False' for r in state)
    dtype = [r for r in state if r['directional_valid'] == 'True']
    for row in dtype:
        assert row['localization_valid'] == 'False' and not row['valid_until_ns']
        assert int(row['full_observation_stamp_ns']) < int(row['last_valid_stamp_ns'])
        assert int(row['directional_valid_until_ns']) <= int(row['full_observation_stamp_ns']) + 6_000_000_000
        assert 0 <= float(row['longitudinal_uncertainty_m']) <= .22

    managers = {}
    for label in ('c1', 'c11_default', 'c11'):
        path = run/label
        if not path.is_dir():
            continue
        heart = rows(path/'heartbeat.csv')
        assert heart
        assert all(r['motion_allowed'] == 'False' and int(r['lease_ms']) == 250 for r in heart)
        metrics = json.loads((path/'metrics.json').read_text())
        assert metrics['upstream_local'] == len(local_stamps) and metrics['upstream_fixes'] == len(full)
        assert metrics['exact_odom_tf_pairs'] == metrics['local_output']
        assert metrics['max_odom_tf_delta'] == 0.
        managers[label] = dict(
            **{k: metrics[k] for k in ('local_output', 'local_measurement_hz', 'local_observed_wall_hz',
                                       'map_anchor_step_m', 'local_period_ms', 'local_callback_ms',
                                       'exact_odom_tf_pairs', 'map_dynamic_samples', 'final_local_rejected',
                                       'final_global_rejected', 'manager_fixes')},
            heartbeat_samples=len(heart), state_reasons=Counter(r['reason'] for r in heart),
            fault_samples=sum(r['state'] == '6' for r in heart), motion_allowed_samples=0)
    return dict(run=run.name, playback=playback, clock_measurement_s=(measure[-1]-measure[0])/1e9,
                clock_samples=len(measure), max_clock_record_gap_s=describe([(b-a)/1e9 for a,b in zip(mono,mono[1:])]),
                p1_samples=len(p1), source_hz=(len(p1)-1)*1e9/(local_stamps[-1]-local_stamps[0]),
                p1_arrival_measurement_age_s=describe(lag), p1_age_before_next_update_s=describe(next_frame_ages),
                p1_arrival_gap_s=describe([(b-a)/1e9 for a,b in zip(local_times,local_times[1:])]),
                full_fixes=len(full), directional_fixes=len(directional), directional_heartbeats=len(dtype),
                accepted_reasons=accepted, rejected_reasons=rejected,
                result_age_s={k: describe(v) for k,v in ages.items()},
                channel_timing_ms={k: {metric: describe(v) for metric,v in channel.items()}
                                   for k,channel in stages.items()}, managers=managers)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run), indent=2, allow_nan=False))
