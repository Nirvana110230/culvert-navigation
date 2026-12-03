#!/usr/bin/env python3
"""Summarize paired DDS output against the published clock and observed heartbeat leases."""
import argparse
from bisect import bisect_right
from collections import Counter
import hashlib
import json
from pathlib import Path

from export_events import NS, csv_rows


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ClockTrace:
    def __init__(self, path):
        rows = list(csv_rows(path))
        self.monotonic = [int(r['observer_monotonic_ns']) for r in rows]
        self.measurement = [int(r['measurement_clock_ns']) for r in rows]
        if (len(rows) < 2
                or any(b <= a for a, b in zip(self.monotonic, self.monotonic[1:]))
                or any(b < a for a, b in zip(self.measurement, self.measurement[1:]))):
            raise ValueError('invalid clock publisher trace')

    def measurement_at(self, monotonic):
        i = bisect_right(self.monotonic, monotonic)
        if i == 0 or i == len(self.monotonic):
            return self.measurement[0 if i == 0 else -1]
        before, after = self.monotonic[i-1:i+1]
        left, right = self.measurement[i-1:i+1]
        return left + (right - left) * (monotonic - before) // (after - before)


def qualification_spans(heartbeat, clock):
    spans = []

    def push(a, b, eligible, reason):
        start, end = clock.measurement_at(a), clock.measurement_at(b)
        if start < end:
            spans.append((start, end, eligible, reason))

    begin, end = clock.monotonic[0], clock.monotonic[-1]
    if not heartbeat:
        raise ValueError('missing localization heartbeat')
    times = [int(r['arrival_mono_ns']) for r in heartbeat]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('heartbeat receipts are not strictly ordered')
    push(begin, min(end, times[0]), False, 'before_first_heartbeat')
    for i, (row, arrival) in enumerate(zip(heartbeat, times)):
        eligible = row['eligible'] == 'True'
        lease_ns = int(row['lease_ms']) * 1_000_000
        if eligible != (int(row['state']) in (1, 2)) or (eligible and lease_ns <= 0):
            raise ValueError('inconsistent localization qualification or lease')
        a, b = max(begin, arrival), min(end, times[i+1]) if i+1 < len(times) else end
        good_until = min(b, arrival + lease_ns) if eligible else a
        push(a, good_until, True, row['reason'])
        push(max(a, good_until), b, False, 'consumer_heartbeat_expired' if eligible else row['reason'])
    if (not spans or spans[0][0] != clock.measurement[0] or spans[-1][1] != clock.measurement[-1]
            or any(a[1] != b[0] for a, b in zip(spans, spans[1:]))):
        raise ValueError('heartbeat and clock traces do not partition the replay window')
    return spans


def score_window(spans, begin, end):
    valid = directional = current_gap = longest_gap = 0
    reasons = Counter()
    for a, b, eligible, reason in spans:
        duration = min(b, end) - max(a, begin)
        if duration <= 0:
            continue
        reasons[reason] += duration
        if eligible:
            valid += duration
            if reason == 'directional_propagating':
                directional += duration
            current_gap = 0
        else:
            current_gap += duration
            longest_gap = max(current_gap, longest_gap)
    if sum(reasons.values()) != end - begin:
        raise ValueError('unscored interval')
    return dict(duration_s=(end-begin)/NS, eligible_s=valid/NS, eligible_pct=100*valid/(end-begin),
                directional_eligible_s=directional/NS, longest_unavailable_s=longest_gap/NS,
                reasons_s={reason: elapsed / NS for reason, elapsed in reasons.items()})


def audit_manager(target, windows, clock):
    metrics = read_json(target / 'metrics.json')
    dispatch = list(csv_rows(target / 'dispatch.csv'))
    heartbeat = list(csv_rows(target / 'heartbeat.csv'))
    full = [int(r['stamp_ns']) for r in dispatch if r['kind'] == 'fix']
    full_stamps = set(full)
    direction = {int(r['stamp_ns']) for r in dispatch if r['kind'] == 'directional'}
    if direction.intersection(full_stamps) or len(full_stamps) != len(full):
        raise ValueError('full and directional input identities overlap or repeat')
    nonzero_corrections = {int(r['correction_ns']) for r in heartbeat if int(r['correction_ns'])}
    full_sequence = []
    previous_count, previous_stamp = 0, 0
    inconsistent_updates = 0
    for r in heartbeat:
        stamp, count = int(r['correction_ns']), int(r['global_applied'])
        if count < previous_count or (count != previous_count and stamp not in full_stamps):
            inconsistent_updates += 1
        if count == previous_count and stamp and stamp != previous_stamp:
            inconsistent_updates += 1
        if count != previous_count:
            full_sequence.append((count, stamp))
        previous_count, previous_stamp = count, stamp
    if (metrics['physical_cmd_publishers'] or any(r['motion_allowed'] != 'False' for r in heartbeat)
            or metrics['exact_odom_tf_pairs'] != metrics['local_output'] or metrics['max_odom_tf_delta'] != 0.):
        raise ValueError('unexpected physical permission or broken odom/TF identity')
    spans = qualification_spans(heartbeat, clock)
    limits = {name: score_window(spans, *bounds) for name, bounds in windows.items()}
    out = dict(heartbeat_count=len(heartbeat), physical_permission_samples=0,
               physical_cmd_publishers=0, exact_odom_tf_pairs=metrics['exact_odom_tf_pairs'],
               local_output=metrics['local_output'], local_measurement_hz=metrics['local_measurement_hz'],
               max_odom_tf_delta=metrics['max_odom_tf_delta'], global_applied=previous_count,
               global_rejected=metrics['final_global_rejected'], unique_full_correction_stamps=len(nonzero_corrections),
               correction_stamps_not_in_full_input=sorted(nonzero_corrections.difference(full_stamps)),
               correction_stamps_from_directional_input=sorted(nonzero_corrections.intersection(direction)),
               unexpected_full_counter_or_stamp_updates=inconsistent_updates,
               full_dispatch_samples=len(full), directional_dispatch_samples=len(direction), windows=limits)
    return out, full_sequence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='output from replay_dds.py')
    parser.add_argument('output', type=Path, help='new comparison JSON')
    parser.add_argument('--reference-ns', type=int, help='optional first P1 measurement stamp for relative times')
    parser.add_argument('--window', action='append', nargs=3, metavar=('LABEL', 'START_NS', 'END_NS'), default=[])
    args = parser.parse_args()
    source = read_json(args.run / 'replay_summary.json')
    clock = ClockTrace(args.run / 'clock_samples.csv')
    begin, end = clock.measurement[0], clock.measurement[-1]
    windows = {'complete_prefix': (begin, end)}
    definitions = {'complete_prefix': dict(requested_ns=[begin, end], covered_ns=[begin, end], clipped=False)}
    for name, start, stop in args.window:
        a, b = int(start), int(stop)
        low, high = max(a, begin), min(b, end)
        if name in definitions or low >= high:
            raise ValueError(f'duplicate or uncovered scoring window {name}')
        windows[name] = low, high
        definitions[name] = dict(requested_ns=[a, b], covered_ns=[low, high], clipped=(a, b) != (low, high))
    if args.reference_ns is not None:
        for name, value in definitions.items():
            value['covered_s_from_first_p1'] = [(t-args.reference_ns)/NS for t in windows[name]]
    manifests, sequence = {}, {}
    files = ('metrics.json', 'heartbeat.csv', 'diagnostics.csv', 'dispatch.csv', 'tf.csv', 'odom.csv')
    for name in ('c11_off', 'c11_directional'):
        target = args.run / name
        manifests[name], sequence[name] = audit_manager(target, windows, clock)
        manifests[name]['last_diagnostics'] = source['last_manager_diagnostics'][name]
        manifests[name]['sha256'] = {file: digest(target / file) for file in files}
    common_dispatch = manifests['c11_off']['sha256']['dispatch.csv'] == manifests['c11_directional']['sha256']['dispatch.csv']
    result = dict(run=str(args.run), board_metadata=source,
                  eligibility_method='Observed heartbeat intervals capped by lease_ms and aligned to the published measurement clock.',
                  first_p1_measurement_ns=args.reference_ns, windows=definitions, managers=manifests,
                  exact_shared_dispatch=common_dispatch,
                  full_correction_sequences_identical=sequence['c11_off'] == sequence['c11_directional'],
                  clock_samples_sha256=digest(args.run / 'clock_samples.csv'))
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
