"""Evaluate the joint run using the frozen R4 time and route definitions."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def analyze(run, out, r4_script_dir, score_native=False):
    sys.path.insert(0, str(r4_script_dir))
    from r4_data import (COMPARISON, E, MAP_SHA, NS, Regions, coverage, health_timeline,
                         interpolate, intervals, local_poses, read, read_csv, reference, route_coverage,
                         stats, write_csv, write_json, episodes)

    front = read(run/'frontend_summary.json')
    replay = read(run/'replay.json')
    slice_meta = read(run/'slice.json')
    first, last = (int(slice_meta[key][1]) for key in
                   ('first_imu_storage_measurement_ns', 'last_imu_storage_measurement_ns'))
    if not ((run/'completed').exists() and all(front['validation'].values()) and
            replay['rate'] == 1 and replay['eof'] and all(replay['dds_acks'].values()) and
            replay['published'] == replay['stored_counts'] and
            slice_meta['first_index'] == 0 and slice_meta['last_index'] == 105):
        raise ValueError('joint_playback_incomplete')
    events = [json.loads(line) for line in (run/'localization.jsonl').read_text(encoding='utf-8').splitlines()]
    matches = [e for e in events if e['kind'] == 'match']
    accepted = [e for e in matches if e['accepted']]
    if {e['map_sha256'] for e in matches} != {MAP_SHA} or any(e.get('navigation_permit') for e in events):
        raise ValueError('unexpected_map_or_navigation_permit')
    for e in accepted:
        if not np.allclose(np.array(e['T_map_W']) @ np.array(e['local']), e['T_map_source'], atol=1e-7):
            raise ValueError('inconsistent_published_transform')
    spans, _, heart = health_timeline(run, first, last)
    local_ns, imu, lever, _, entry_lidar = local_poses(run)
    ref_ns, ref = reference(lever)
    site = int(ref_ns[0])
    local0 = int(local_ns[0])
    regions = Regions(ref_ns, ref)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out/'states.csv', [dict(s, start_s=(s['start_ns']-site)/NS, end_s=(s['end_ns']-site)/NS)
                                 for s in spans])
    interruptions = episodes(out)
    write_csv(out/'interruptions.csv', interruptions)
    regional, _ = route_coverage(first, last, spans, regions)
    motion = read_csv(COMPARISON/'motion/motion_1s.csv')
    active = [(site+round(float(r['t0_s'])*NS), site+round(float(r['t1_s'])*NS))
              for r in motion if r['run'] == '4' and r['moving'] == 'True']
    north = [(site+round(a*NS), site+round(b*NS)) for a,b in ((440.699,450.199),(619.699,630.699))]
    scope = dict(north_out=intervals(spans, north[:1]), north_return=intervals(spans, north[1:]))
    for r in read_csv(COMPARISON/'geometry/R4_revisit_windows.csv'):
        begin, end = (site + round(float(r[k])*NS) for k in ('supported_t0_s','supported_t1_s'))
        scope[r['zone']+'_'+r['visit']] = intervals(spans, [(begin, end)])

    t = np.array([e['stamp_ns'] for e in accepted], dtype=np.int64)
    expected, known = interpolate(ref_ns, ref, t)
    entry, entry_ok = interpolate(local_ns, entry_lidar, t)
    pos = []
    route_mismatch = []
    for e, expected_pose, known_sample, entry_pose, entry_known in zip(accepted, expected, known, entry, entry_ok):
        if not (known_sample and entry_known):
            continue
        stamp = e['stamp_ns']
        fixed = np.array(e['T_map_source'])
        _, section, _, axis = regions.label(stamp, expected_pose)
        miss = fixed[:3, 3]-expected_pose[:3, 3]
        online_along = fixed[:2, 3]-entry_pose[:2, 3]
        jump = np.linalg.norm(miss)
        winner = next(c for c in e['candidates'] if c['id']==e['candidate_id'])
        row = dict(stamp_ns=stamp, field_s=(stamp-site)/NS, region=section, reference_gap_m=jump, ref_z_m=miss[2],
                   ref_along_m=float(miss[:2]@axis) if axis is not None else None,
                   entry_to_map_along_m=float(online_along@axis) if axis is not None else None,
                   bounded_longitudinal=e['reason']=='confirmed_with_bounded_longitudinal_odometry',
                   held_along_margin_m=winner.get('held_along_margin_m'),
                   held_cost_m=winner.get('held_cost_m'),
                   map_x=fixed[0, 3], map_y=fixed[1, 3], map_z=fixed[2, 3],
                   reference_x=expected_pose[0, 3], reference_y=expected_pose[1, 3])
        if jump > 2.:
            route_mismatch.append(row)
        pos.append(row)
    write_csv(out/'accepted_geometry.csv', pos)
    for name, metrics in regional.items():
        group = [r for r in pos if r['region'] == name]
        metrics.update(ratio=metrics['valid_s']/metrics['total_s'], updates=len(group),
                       bounded_longitudinal_updates=sum(r['bounded_longitudinal'] for r in group),
                       held_along_margin_m=stats(r['held_along_margin_m'] for r in group),
                       ref_distance_m=stats(r['reference_gap_m'] for r in group),
                       along_reference_abs_m=stats(abs(r['ref_along_m']) for r in group if r['ref_along_m'] is not None),
                       along_entry_abs_m=stats(abs(r['entry_to_map_along_m']) for r in group if r['entry_to_map_along_m'] is not None))

    # Evaluate the last correction that was actually published at each
    # historically distinctive native scan. Both poses use the IMU reference.
    samples = sorted({int(h['measurement_clock_ns']): h for h in heart}.items())
    sample_ns = [item[0] for item in samples]
    transforms = {r['stamp_ns']: np.array(r['T_map_W']) for r in accepted}
    cases = read(E/'case_search.json')
    case_stamps = np.array([r['stamp_ns'] for r in cases], dtype=np.int64)
    case_imu, case_known = interpolate(local_ns, imu, case_stamps)
    if score_native:
        from scene import Scenes, geomscore, voxels
        scenes = Scenes()
    audits = []
    for c, imu_at, known in zip(cases, case_imu, case_known):
        stamp = c['stamp_ns']
        idx = bisect_right(sample_ns, stamp)-1
        pub = samples[idx][1]
        case = dict(frame=c['frame'], field_s=c['field_s'], region=c['region'], reference_label=c['label'],
                    best_cost_m=c['best']['cost'], alternative_cost_m=(c.get('alternative') or {}).get('cost'),
                    reason=pub['reason'])
        lease = int(pub['last_valid_stamp_ns'] or 0)
        valid = (known and idx >= 0 and pub['localization_valid'] == 'True' and
                 stamp < int(pub['valid_until_ns'] or 0) and lease in transforms and
                 stamp < sample_ns[idx] + round(float(pub['remaining_validity_s'])*NS))
        case['valid'] = bool(valid)
        if valid:
            pose = transforms[lease] @ imu_at
            best = np.array(c['best_pose'])
            offset = pose[:3, 3]-best[:3, 3]
            yaw = Rotation.from_matrix(pose[:3,:3] @ best[:3,:3].T).as_euler('xyz', degrees=True)[2]
            case.update(xy_gap_m=np.linalg.norm(offset[:2]), z_delta_m=offset[2],
                        pos_gap_m=np.linalg.norm(offset), yaw_delta_deg=yaw, lease_age_s=(stamp-lease)/NS)
            if score_native:
                source = scenes.native(c['frame'])
                radius = np.linalg.norm(source, axis=1)
                hold = voxels(source[(np.arange(len(source)) % 3 == 0) & (radius > .4) & (radius < 12.)], .12)
                score = geomscore(scenes.tree, hold, pose)
                case.update(native_output_cost_m=score['cost'], native_output_hit20=score['hit20'])
        audits.append(case)
    write_csv(out/'native_case_audit.csv', audits)
    ages = [(int(h['measurement_clock_ns'])-int(h['last_valid_stamp_ns']))/NS for h in heart
            if h['localization_valid']=='True' and h['last_valid_stamp_ns']]
    invalid_valid_flags = [dict(stamp_ns=int(h['measurement_clock_ns']), last_valid=int(h['last_valid_stamp_ns']),
                                valid_until_ns=int(h['valid_until_ns'])) for h in heart
                           if h['localization_valid']=='True' and
                           int(h['measurement_clock_ns']) >= int(h['valid_until_ns'])]
    supported = [c for c in audits if c['valid'] and c['alternative_cost_m'] is not None and
                 c['alternative_cost_m']-c['best_cost_m'] >= .025]
    disputed = [c for c in supported if c['xy_gap_m'] > .30 or
                abs(c['z_delta_m']) > .25 or abs(c['yaw_delta_deg']) > 5.]
    workers = [dict(field_s=(r['measurement_clock_ns']-site)/NS, kind=r['kind'], reason=r['reason'],
                    epoch=r['epoch'], generation=r['generation'], detail=r.get('detail'))
               for r in events if r['kind'] in ('worker_error','worker_reloaded')]
    times = lambda key, rows: stats(r.get(key) for r in rows)
    stages = {phase: {k:stats(r['runtime_stage_ms'][k] for r in matches if r.get('runtime_stage_ms') and
                              (r['submitted_state']=='TRACKING') == (phase=='tracking'))
                      for k in ('search_and_split','worker_rpc','heldout')}
              for phase in ('tracking','search')}
    summary = dict(bag=coverage(spans), moving=intervals(spans, active), regional=regional, named_windows=scope,
                   groups=len(matches), accepted=len(accepted), first_valid_from_source_s=(
                       (accepted[0]['measurement_clock_ns']-local0)/NS if accepted else None),
                   first_valid_from_imu_s=((accepted[0]['measurement_clock_ns']-first)/NS if accepted else None),
                   last_valid_field_s=((accepted[-1]['stamp_ns']-site)/NS if accepted else None),
                   match_reasons=dict(Counter(r['reason'] for r in matches)),
                   guard_reasons=dict(Counter(r['reason'] for r in events if r['kind']=='propagation')),
                   event_counts=dict(Counter(r['kind'] for r in events)), worker_lifecycle=workers,
                   interruptions=len(interruptions), recovered=sum(r['recovered'] for r in interruptions),
                   recovered_s=stats(r['duration_s'] for r in interruptions if r['recovered']),
                   longest_interruption=max(interruptions,key=lambda r:r['duration_s'],default=None),
                   terminal=[r for r in interruptions if not r['recovered']],
                   geometry_gaps_over_2m=len(route_mismatch), geometry_gap_candidates=route_mismatch,
                   native_cases=audits, native_distinct_valid_cases=len(supported),
                   native_distinct_disputed_cases=disputed, replay_rate=front['realized_storage_rate'],
                   e2e_ms=times('end_to_end_ms',matches), tracking_ms=times('end_to_end_ms',
                       [r for r in matches if r['submitted_state']=='TRACKING']),
                   search_ms=times('end_to_end_ms',[r for r in matches if r['submitted_state']!='TRACKING']),
                   runtime_stages_ms=stages,
                   result_age_s=times('result_age_s',accepted), heartbeat_measurement_age_s=stats(ages),
                   expired_lease_valid_flags=invalid_valid_flags,
                   front={k:front[k] for k in ('source_exact_pairs','adapter_exact_output_triples','processes',
                            'system_cpu_percent','max_thermal_zone_c','mem_available_mib','processing_periodic_snapshot',
                            'raw_mapper_input_counts','validation','diagnostics')})
    write_json(out/'metrics.json',summary)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--r4-scripts',type=Path,required=True)
    parser.add_argument('--score-native',action='store_true')
    args=parser.parse_args()
    analyze(args.run,args.output,args.r4_scripts,args.score_native)
