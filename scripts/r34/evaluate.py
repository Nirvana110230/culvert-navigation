"""Recompute R4 coverage and audit R3.4 channels, causal fits and leases."""
from argparse import ArgumentParser
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
import runpy
import sys

ROOT = Path(__file__).resolve().parents[2]
AUDIT_WINDOWS = {
    'main_weak': (300., 326.),
    'axial_384': (380., 389.),
    'north_out': (440.699, 450.199),
    'upper_loss': (465.229561178, 484.833857048),
    'upper_cold_range': (477., 500.),
    'upper_competition': (530., 536.),
    'north_return': (619.699, 630.699),
    'main_repeat': (684., 691.),
    'south': (846., 854.),
}


def lease_attribution(rows, first, last, channel):
    samples = {first: {}}
    for row in rows:
        time = int(row['measurement_clock_ns'])
        if time <= last:
            samples[max(first, time)] = row
    counts = Counter()
    lost = Counter()
    for start, stop in pairwise(sorted({*samples, last})):
        row = samples[start]
        if row.get('localization_valid') != 'True':
            lost[row.get('reason', 'before_source')] += stop-start
            continue
        stamp = int(row['last_valid_stamp_ns'])
        end = min(int(row['valid_until_ns']), start + round(float(row['remaining_validity_s'])*1e9))
        live = max(0, min(stop, end) - start)
        counts[channel[stamp]] += live
        lost['validity_expired'] += stop-start-live
    return tuple({key: value/1e9 for key, value in bucket.items() if value} for bucket in (counts, lost))


def analyze(run, out, r4_scripts, score_native):
    old = runpy.run_path(str(ROOT/'scripts/r33/evaluate.py'))
    old['analyze'](run, out, r4_scripts, score_native)
    sys.path.insert(0, str(r4_scripts))
    from r4_data import NS, intervals, local_poses, read, read_csv, reference, stats, write_csv, write_json

    source = {int(r['stamp_ns']): float(r['wall_monotonic_s']) for r in read_csv(run/'source_states.csv')}
    meta = read(run/'slice.json')
    first, last = (int(meta[k][1]) for k in ('first_imu_storage_measurement_ns', 'last_imu_storage_measurement_ns'))
    _, _, lever, _, _ = local_poses(run)
    site = int(reference(lever)[0][0])
    with (run/'localization.jsonl').open(encoding='utf-8') as stream:
        events = [json.loads(line) for line in stream]
    matches = [row for row in events if row['kind'] == 'match']
    submits = {r['stamp_ns']: r for r in events if r['kind'] == 'submit'}
    accepted = {r['stamp_ns']: r['channel'] for r in matches if r['accepted']}
    enhanced = {r['stamp_ns']: r for r in matches if r['channel'] == 'submap'}
    violations = []
    audit = []
    weak = []
    for stamp, row in enhanced.items():
        q = row['submap']
        fit = q['fit_stamps_ns']
        submit = submits[stamp]
        if (sorted(set(fit)) != fit or not fit or fit[-1] >= stamp or q['confirmation_stamp_ns'] != stamp or
                q['fit_scans'] != len(fit) or not submit['submap_requested']):
            violations.append([stamp, 'bad_fit_interval'])
        if any(s not in source for s in fit):
            weak.append([stamp, 'fit_stamp_missing_from_parallel_capture'])
        if any(source.get(s, 0.) > submit['monotonic_ns']/NS for s in fit):
            weak.append([stamp, 'parallel_capture_arrived_after_localizer_dispatch'])
        win = next((c for c in row['candidates'] if c['id'] == row['candidate_id']), {})
        votes = win.get('independent_stamps_ns', [])
        if row['reason'] == 'confirmed_submap_place':
            if (len(votes) != 3 or votes[-1] != stamp or sorted(set(votes)) != votes or
                    any(v not in enhanced for v in votes)):
                violations.append([stamp, 'bad_confirmation_sequence'])
            elif any(set(votes) & set(enhanced[v]['submap']['fit_stamps_ns']) for v in votes):
                violations.append([stamp, 'fit_reused_confirmation_scan'])
        audit.append(dict(stamp_ns=stamp, field_s=(stamp-site)/NS, accepted=row['accepted'], reason=row['reason'],
                          phase=row['submitted_state'], fit_stamps_ns=' '.join(map(str, fit)),
                          confirmation_stamps_ns=' '.join(map(str, votes)),
                          scans=len(fit), duration_s=q['duration_s'], baseline_m=q['baseline_m'],
                          sweep_deg=q['sweep_deg'], points=q['points'], held_current=q['held_current'],
                          held_history=q['held_history'], min_overlap=q['min_overlap'],
                          fit_dx_m=q['span_m'][0], fit_dy_m=q['span_m'][1], fit_dz_m=q['span_m'][2],
                          current_dx_m=q['current_span_m'][0], current_dy_m=q['current_span_m'][1],
                          current_dz_m=q['current_span_m'][2], fresh_margin_m=win.get('fresh_margin_m'),
                          history_margin_m=win.get('history_along_margin_m'),
                          fresh_peer_margin_m=win.get('held_peer_margin_m'),
                          history_peer_margin_m=win.get('history_peer_margin_m'),
                          marginal_longitudinal=win.get('marginal_ratio', {}).get('longitudinal'),
                          longitudinal_observed=win.get('submap_longitudinal_observed'),
                          latency_ms=row['end_to_end_ms'], age_s=row['result_age_s']))
    write_csv(out/'submap_groups.csv', audit)
    stats_by_channel = {}
    for channel in ('single', 'submap'):
        group = [r for r in matches if r['channel'] == channel]
        by_phase = {k: [r for r in group if (r['submitted_state'] == 'TRACKING') == (k == 'tracking')]
                    for k in ('tracking', 'search')}
        stats_by_channel[channel] = dict(groups=len(group), accepted=sum(r['accepted'] for r in group),
                                         reason=dict(Counter(r['reason'] for r in group)),
                                         end_to_end_ms=stats(r['end_to_end_ms'] for r in group),
                                         age_s=stats(r['result_age_s'] for r in group if r['accepted']),
                                         tracking_ms=stats(r['end_to_end_ms'] for r in by_phase['tracking']),
                                         search_ms=stats(r['end_to_end_ms'] for r in by_phase['search']),
                                         stages_ms={k: stats(r['runtime_stage_ms'][k] for r in group)
                                                    for k in ('search_and_split', 'worker_rpc', 'heldout')})

    states = read_csv(out/'states.csv')
    for row in states:
        row.update(start_ns=int(row['start_ns']), end_ns=int(row['end_ns']), valid=row['valid'] == 'True')
    contribution, lost = lease_attribution(read_csv(run/'published_states.csv'), first, last, accepted)
    summary = read(out/'metrics.json')
    if abs(sum(contribution.values())-summary['bag']['valid_s']) > 1e-6:
        raise ValueError('channel_lease_attribution_does_not_match_r4_integration')
    requests = sum(r['submap_requested'] for r in submits.values())
    summary.update(r34=dict(
        channels=stats_by_channel, submap_requests=requests,
        requested_but_single=dict(Counter(r['submap']['quality'] if r.get('submap') else 'insufficient_reserved_history'
                                        for r in matches if submits[r['stamp_ns']]['submap_requested'] and
                                        r['channel'] != 'submap')),
        submap_geometry={k: stats(r[k] for r in audit)
                         for k in ('scans', 'duration_s', 'baseline_m', 'sweep_deg', 'points', 'min_overlap',
                                   'fit_dx_m', 'fit_dy_m', 'fit_dz_m', 'current_dx_m', 'current_dy_m', 'current_dz_m')},
        longitudinal_geometry_updates=sum(r['accepted'] and r['longitudinal_observed'] is True for r in audit),
        valid_seconds_by_issuing_channel=contribution,
        invalid_seconds_by_heartbeat_reason=lost,
        causal_violations=violations, cross_process_capture_notes=weak,
        fit_or_confirmation_rows_audited=len(audit),
        queue_wait_ms=stats(r['queue_wait_ms'] for r in matches),
        input_and_drop_counts=dict(Counter(r['reason'] for r in events if r['kind'] in ('drop', 'input_reject'))),
        audit_windows={k: intervals(states, [(site+round(lo*NS),site+round(hi*NS))])
                       for k, (lo, hi) in AUDIT_WINDOWS.items()}))
    write_json(out/'metrics.json', summary)
    if violations:
        raise ValueError(f'{len(violations)} causal violations. See metrics.json.')


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--r4-scripts', type=Path, required=True)
    parser.add_argument('--score-native', action='store_true')
    args = parser.parse_args()
    analyze(args.run, args.output, args.r4_scripts, args.score_native)
