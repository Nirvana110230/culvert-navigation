#!/usr/bin/env python3
"""Export the archived ROS observer arrivals as one causal CSV for offline replay."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path


NS = 1_000_000_000
POSE = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
FIELDS = ('mono_ns', 'kind', 'stamp_ns', 'clock_ns', *POSE, 'ax', 'ay', 'az',
          'full_anchor_stamp_ns', 'valid_until_ns', 'longitudinal_uncertainty_m',
          'metadata_observer_mono_ns', 'metadata_clock_ns', 'r34_axis_limited')
R34_AXIS_REASON = 'confirmed_with_bounded_longitudinal_odometry'


def csv_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as source:
        yield from csv.DictReader(source)


def append_monotonic(previous, value, field):
    if value <= 0 or (previous and value <= previous[-1]):
        raise ValueError(f'{field} does not advance at {value}')
    previous.append(value)


def pose_events(path, kind):
    stamps, arrivals = [], []
    events = []
    for row in csv_rows(path):
        stamp = int(row['stamp_ns'])
        mono = int(row['observer_monotonic_ns'])
        append_monotonic(stamps, stamp, f'{path.name} stamp_ns')
        append_monotonic(arrivals, mono, f'{path.name} observer_monotonic_ns')
        if kind != 'local' and (row['frame'] != 'map_gravity' or row['source'] != 'livo_lidar'):
            raise ValueError(f'wrong map or source frame at {stamp}')
        pose = tuple(float(row[key]) for key in POSE)
        if not all(map(math.isfinite, pose)) or abs(math.hypot(*pose[3:]) - 1.) > .05:
            raise ValueError(f'invalid pose at {stamp}')
        events.append(dict(mono_ns=mono, kind=kind, stamp_ns=stamp, **dict(zip(POSE, pose))))
    if not events and kind in ('local', 'full'):
        raise ValueError(f'{path} has no {kind} poses')
    return events


def clock_events(path):
    arrivals, events = [], []
    previous = 0
    for row in csv_rows(path):
        mono = int(row['observer_monotonic_ns'])
        stamp = int(row['measurement_clock_ns'])
        append_monotonic(arrivals, mono, 'clock observer_monotonic_ns')
        if stamp <= 0 or stamp < previous:
            raise ValueError(f'non-positive or reversed clock at {mono}')
        events.append(dict(mono_ns=mono, kind='clock', stamp_ns=stamp, clock_ns=stamp))
        previous = stamp
    if not events:
        raise ValueError(f'{path} contains no clock samples')
    return events


def r34_axis_stamps(path, full):
    recorded = {event['stamp_ns'] for event in full}
    seen, limited = set(), set()
    with path.open(encoding='utf-8-sig') as source:
        for line in source:
            row = json.loads(line)
            if row.get('kind') != 'match' or row.get('accepted') is not True:
                continue
            stamp = row['stamp_ns']
            if stamp not in recorded:
                continue
            if (row['last_valid_stamp_ns'] != stamp or row['map_frame'] != 'map_gravity'
                    or row['source_frame'] != 'livo_lidar' or stamp in seen):
                raise ValueError(f'ambiguous R3.4 signature metadata at {stamp}')
            seen.add(stamp)
            if row['reason'] == R34_AXIS_REASON:
                limited.add(stamp)
    if seen != recorded:
        raise ValueError(f'{len(recorded - seen)} captured full R3.4 poses lack same-stamp signing metadata')
    return limited


def complete_directional_events(path, directionals, full, clock):
    wanted = {event['stamp_ns'] for event in directionals}
    reports = defaultdict(list)
    for row in csv_rows(path):
        if row['observation_kind'] == 'directional' and row['directional_valid'] == 'True':
            stamp = int(row['last_valid_stamp_ns'])
            if stamp not in wanted:
                continue
            if 'quality_stamp_ns' in row and (
                    not row['quality_stamp_ns'] or int(row['quality_stamp_ns']) != stamp):
                continue
            if (row['localization_valid'] != 'False' or row['navigation_permit'] != 'False'
                    or row['clock_status'] != 'running'):
                raise ValueError(f'invalid directional status at {stamp}')
            reports[stamp].append(row)
    full_arrivals = [event['mono_ns'] for event in full]
    clock_arrivals = [event['mono_ns'] for event in clock]
    keys = ('full_observation_stamp_ns', 'directional_valid_until_ns',
            'longitudinal_uncertainty_m', 'directional_axis_yaw_deg')
    for event in directionals:
        stamp, mono = event['stamp_ns'], event['mono_ns']
        rows = reports.get(stamp, [])
        signatures = {tuple(row[key] for key in keys) for row in rows}
        if len(signatures) != 1:
            raise ValueError(f'no unique exact-stamp directional metadata at {stamp}')
        row = min(rows, key=lambda value: int(value['observer_monotonic_ns']))
        anchor, lease, uncertainty, yaw = signatures.pop()
        anchor, lease = int(anchor), int(lease)
        uncertainty, yaw = float(uncertainty), float(yaw)
        j = bisect_left(full_arrivals, mono) - 1
        k = bisect_right(clock_arrivals, mono) - 1
        if j < 0 or full[j]['stamp_ns'] != anchor or not 0 < stamp - anchor < 6 * NS:
            raise ValueError(f'missing or inconsistent prior full anchor at {stamp}')
        if not math.isfinite(yaw) or not 0. <= uncertainty <= .22:
            raise ValueError(f'invalid R3.5 axis or uncertainty at {stamp}')
        valid_until = min(lease, stamp + 1_050_000_000, anchor + 6 * NS)
        metadata_mono = int(row['observer_monotonic_ns'])
        metadata_clock = int(row['measurement_clock_ns'])
        remaining = float(row['directional_remaining_validity_s'])
        if (k < 0 or metadata_mono <= 0 or metadata_clock <= 0 or not math.isfinite(remaining)
                or remaining <= 0. or valid_until <= max(stamp, clock[k]['stamp_ns'], metadata_clock)):
            raise ValueError(f'directional lease already expired on arrival at {stamp}')
        angle = math.radians(yaw)
        event.update(ax=math.cos(angle), ay=math.sin(angle), az=0., full_anchor_stamp_ns=anchor,
                     valid_until_ns=valid_until, longitudinal_uncertainty_m=uncertainty,
                     metadata_observer_mono_ns=metadata_mono, metadata_clock_ns=metadata_clock)


def prepare_events(run, r34_log=None, drop_r34_axis_limited=False, seconds=None):
    clock = clock_events(run / 'clock_samples.csv')
    local = pose_events(run / 'source_states.csv', 'local')
    full = pose_events(run / 'global_trajectory.csv', 'full')
    directionals = []
    r34_axis_limited = set()
    if r34_log is not None:
        r34_axis_limited = r34_axis_stamps(r34_log, full)
        for event in full:
            event['r34_axis_limited'] = int(event['stamp_ns'] in r34_axis_limited)
    else:
        directionals = pose_events(run / 'directional_trajectory.csv', 'directional')
        if {event['stamp_ns'] for event in directionals} & {event['stamp_ns'] for event in full}:
            raise ValueError('full and directional observations share a stamp')
        complete_directional_events(run / 'published_states.csv', directionals, full, clock)
        for event in full:
            event['r34_axis_limited'] = 0
    events = sorted((*clock, *local, *full, *directionals), key=lambda row: row['mono_ns'])
    if events[0]['kind'] != 'clock':
        raise ValueError('a pose was captured before the first measurement clock')
    origin = events[0]['stamp_ns']
    cutoff = origin + round(seconds * NS) if seconds is not None else None
    emitted = []
    counts = Counter()
    latest_clock = previous_mono = removed = r34_axis_retained = 0
    for row in events:
        mono = row['mono_ns']
        if mono <= previous_mono:
            raise ValueError(f'ambiguous capture order at {mono}')
        previous_mono = mono
        if row['kind'] == 'clock':
            latest_clock = row['stamp_ns']
        if cutoff is not None and latest_clock > cutoff:
            break
        if row.get('r34_axis_limited'):
            if drop_r34_axis_limited:
                removed += 1
                continue
            r34_axis_retained += 1
        row['clock_ns'] = latest_clock
        emitted.append(row)
        counts[row['kind']] += 1
    metadata_skew_ms = [(row['metadata_observer_mono_ns'] - row['mono_ns']) / 1e6
                        for row in emitted if row['kind'] == 'directional']
    summary = dict(first_mono_ns=emitted[0]['mono_ns'], first_clock_ns=origin,
                   last_clock_ns=emitted[-1]['clock_ns'], rows=dict(counts),
                   r34_axis_limited_in_source=len(r34_axis_limited),
                   r34_axis_limited_retained=r34_axis_retained, r34_axis_limited_dropped=removed,
                   directional_metadata_observer_skew_ms=(min(metadata_skew_ms), max(metadata_skew_ms))
                   if metadata_skew_ms else None)
    return emitted, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='archived 1x observer directory')
    parser.add_argument('output', type=Path, help='new output CSV')
    parser.add_argument('--seconds', type=float, help='measurement-clock prefix length from the first archived clock')
    parser.add_argument('--r34-log', type=Path, help='R3.4 JSONL with exact-stamp acceptance reports')
    parser.add_argument('--drop-r34-axis-limited', action='store_true')
    args = parser.parse_args()
    if args.drop_r34_axis_limited and args.r34_log is None:
        parser.error('--drop-r34-axis-limited requires --r34-log')
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0.):
        parser.error('--seconds must be finite and positive')
    try:
        events, summary = prepare_events(args.run, args.r34_log, args.drop_r34_axis_limited, args.seconds)
        with args.output.open('x', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator='\n')
            writer.writeheader()
            writer.writerows(events)
    except (KeyError, OSError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')
    print(json.dumps(summary, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    main()
