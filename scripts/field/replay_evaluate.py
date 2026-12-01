"""按本袋 IMU 时轴、发布心跳和 P1 位姿复算，不加载历史录次的轨迹或时间窗。"""
import argparse
from collections import Counter
import csv
from itertools import pairwise
import json
from pathlib import Path
import runpy
import sys

import numpy as np

from replay_bag import INPUTS

NS = 10**9
MAP_SHA = 'fd40af24e478a4897cca398bb824c555cff79df2557f63dc39dae36634a25fc4'


def read_csv(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, fields, rows):
    with path.open('x', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


def stats(values):
    if not values:
        return {'n': 0}
    return dict(n=len(values), **dict(zip(('min', 'p50', 'p95', 'max'),
                                         map(float, np.percentile(values, [0, 50, 95, 100])))))


def intervals(heart, first, last):
    records = {first: {}}
    for row in heart:
        time = int(row['measurement_clock_ns'])
        if time <= last:
            records[max(first, time)] = row
    spans = []

    def add(start, end, valid, state, reason):
        if end > start:
            if spans and (valid, state, reason) == tuple(spans[-1][k] for k in ('valid', 'state', 'reason')):
                spans[-1]['end_ns'] = end
            else:
                spans.append(dict(start_ns=start, end_ns=end, valid=valid, state=state, reason=reason))

    for start, stop in pairwise(sorted(set(records) | {last})):
        row = records[start]
        state = row.get('state', 'UNINITIALIZED')
        reason = row.get('reason', 'before_source')
        if row.get('localization_valid') == 'True':
            deadline = min(int(row['valid_until_ns']), start + round(float(row['remaining_validity_s'])*NS))
            split = min(stop, max(start, deadline))
            add(start, split, True, state, reason)
            add(split, stop, False, state, 'validity_expired')
        else:
            add(start, stop, False, state, reason)
    return spans


def interruptions(spans, origin):
    seen_valid = False
    lost, active = [], None
    for row in spans:
        if row['valid']:
            seen_valid = True
            if active is not None:
                active['recovered'] = True
                active = None
        elif seen_valid:
            if active is None:
                active = dict(start_s=(row['start_ns']-origin)/NS, first_reason=row['reason'], recovered=False)
                lost.append(active)
            active.update(end_s=(row['end_ns']-origin)/NS)
            active['duration_s'] = active['end_s']-active['start_s']
    return lost


def motion(run, spans):
    rows = read_csv(run/'source_states.csv')
    stamps = np.asarray([int(r['stamp_ns']) for r in rows], dtype=np.int64)
    xyz = np.array([[float(r[k]) for k in ('tx','ty','tz')] for r in rows])
    if not len(rows) or np.any(np.diff(stamps) <= 0) or not np.isfinite(xyz).all():
        raise ValueError('missing or unordered P1 trajectory')
    first, last = max(spans[0]['start_ns'], int(stamps[0])), min(spans[-1]['end_ns'], int(stamps[-1]))
    span_index = valid = total = unknown = 0
    # P1 的 1 秒三维速度代理；跳过跨越 0.51 秒以上无位姿观测的整格。
    for left in range(first, last, NS):
        right = min(left+NS, last)
        lo, hi = max(0, np.searchsorted(stamps, left, side='right')-1), np.searchsorted(stamps, right)
        if np.any(np.diff(stamps[lo:hi+1]) > 510_000_000):
            unknown += right-left
            continue
        ab = np.array([np.interp([left-stamps[0], right-stamps[0]], stamps[lo:hi+1]-stamps[0], col[lo:hi+1])
                       for col in xyz.T])
        if np.linalg.norm(ab[:,1]-ab[:,0]) <= .05 * (right-left)/NS:
            continue
        total += right-left
        while spans[span_index]['end_ns'] <= left:
            span_index += 1
        index = span_index
        while index < len(spans) and spans[index]['start_ns'] < right:
            s = spans[index]
            if s['valid']:
                valid += max(0, min(right,s['end_ns']) - max(left,s['start_ns']))
            index += 1
    return dict(total_s=total/NS, valid_s=valid/NS, ratio=valid/total if total else None,
                missing_p1_s=(first-spans[0]['start_ns'] + spans[-1]['end_ns']-last + unknown)/NS,
                source='this_replay_P1_IMU_origin_3D_step_per_1s', speed_threshold_m_s=.05)


def analyze(run, out):
    read = lambda name: json.loads((run/name).read_bytes())
    selection, front, replay = [read(k) for k in ('slice.json','frontend_summary.json','replay.json')]
    first, last = (int(selection[k][1]) for k in ('first_imu_storage_measurement_ns','last_imu_storage_measurement_ns'))
    expected = {k: selection['selected_topic_counts'][k] for k in INPUTS}
    if not ((run/'completed').is_file() and front['validation'] and all(front['validation'].values())
            and replay['rate'] == 1 and replay['eof'] and replay['dds_acks'] == dict.fromkeys(INPUTS, True)
            and replay['published'] == replay['stored_counts'] == front['raw_mapper_input_counts'] == expected
            and selection['scope'] in ('full_bag','prefix') and last > first):
        raise ValueError('incomplete joint playback')
    if selection['scope'] == 'full_bag' and len(selection['shards']) != selection['source_shard_count']:
        raise ValueError('incomplete original shard list')
    heart = read_csv(run/'published_states.csv')
    clock = sorted({int(row['measurement_clock_ns']) for row in heart if first <= int(row['measurement_clock_ns']) <= last})
    if not clock or any(row['navigation_permit'] != 'False' for row in heart):
        raise ValueError('missing heartbeat or navigation permit raised')
    max_gap = max((b-a for a,b in pairwise([*clock, last])), default=0)/NS
    if max_gap > 1.05:
        raise ValueError(f'heartbeat capture gap {max_gap:.3f}s')
    channels, reasons, events, guard = {}, Counter(), Counter(), Counter()
    latency, age, queue, accepted_poses = [], [], [], []
    accepted_before_capture = 0
    with (run/'localization.jsonl').open(encoding='utf8') as stream:
        for line in stream:
            row = json.loads(line)
            kind = row['kind']
            events[kind] += 1
            if row.get('navigation_permit'):
                raise ValueError('unexpected navigation permit')
            if kind == 'propagation':
                guard[row['reason']] += 1
            if kind != 'match':
                continue
            if row['map_sha256'] != MAP_SHA:
                raise ValueError('wrong map')
            reasons[row['reason']] += 1
            latency.append(row['end_to_end_ms'])
            queue.append(row['queue_wait_ms'])
            if row['accepted']:
                stamp = row['stamp_ns']
                if stamp in channels:
                    raise ValueError('two accepted matches for one scan')
                if not np.allclose(np.asarray(row['T_map_W']) @ row['local'], row['T_map_source'], atol=1e-7):
                    raise ValueError('inconsistent transform')
                channels[stamp] = row['channel']
                age.append(row['result_age_s'])
                accepted_before_capture += row['measurement_clock_ns'] < clock[0]
                m = np.asarray(row['T_map_source'])
                accepted_poses.append(dict(stamp_ns=stamp, channel=row['channel'], reason=row['reason'],
                                           x=m[0,3], y=m[1,3], z=m[2,3], matrix=json.dumps(m.tolist())))
    if accepted_before_capture:
        raise ValueError('heartbeat capture started after first accepted match')
    spans = intervals(heart, first, last)
    project = Path(__file__).resolve().parents[2]
    frozen = project/'scripts/r34/evaluate.py'
    if not frozen.is_file():
        frozen = Path('/home/orangepi/culvert_navigation_ws/r34_20261201/scripts/r34/evaluate.py')
    # 共用已验 R3.4 的签发通道积分；另以逐区间积分交叉检查。
    channel_s, lost_s = runpy.run_path(str(frozen))['lease_attribution'](heart, first, last, channels)
    total, valid = (last-first)/NS, sum(r['end_ns']-r['start_ns'] for r in spans if r['valid'])/NS
    if abs(valid-sum(channel_s.values())) > 1e-6 or abs(total-valid-sum(lost_s.values())) > 1e-6:
        raise ValueError('R3.4 lease integral disagrees with spans')
    lost = interruptions(spans, first)
    expired = sum(row['localization_valid']=='True' and int(row['measurement_clock_ns']) >= int(row['valid_until_ns'])
                  for row in heart)
    valid_starts = [r['start_ns'] for r in spans if r['valid']]
    summary = dict(scope=selection['scope'], raw_bag=selection['source'], source_shards=selection['source_shard_count'],
                   selected_shards=len(selection['shards']), input_messages=expected, map_sha256=MAP_SHA,
                   first_imu_ns=first, last_imu_ns=last,
                   bag=dict(valid_s=valid,total_s=total,ratio=valid/total), moving=motion(run, spans),
                   first_published_valid_from_imu_s=(valid_starts[0]-first)/NS if valid_starts else None,
                   interruptions=len(lost), recovered=sum(r['recovered'] for r in lost),
                   longest_interruption=max(lost, key=lambda r:r['duration_s'], default=None),
                   events=dict(events), match_reasons=dict(reasons), propagation_reasons=dict(guard),
                   groups=len(latency), accepted=len(channels), accepted_by_channel=dict(Counter(channels.values())),
                   valid_seconds_by_issuing_channel=channel_s, invalid_seconds_by_heartbeat_reason=lost_s,
                   e2e_ms=stats(latency), queue_wait_ms=stats(queue), accepted_age_s=stats(age),
                   first_heartbeat_delay_s=(clock[0]-first)/NS, max_heartbeat_gap_s=max_gap,
                   expired_valid_heartbeats=expired, navigation_permit_count=0,
                   realized_storage_rate=front['realized_storage_rate'])
    out.mkdir(parents=True, exist_ok=False)
    write_csv(out/'states.csv', ('start_ns','end_ns','valid','state','reason'), spans)
    write_csv(out/'interruptions.csv', ('start_s','end_s','duration_s','first_reason','recovered'), lost)
    write_csv(out/'accepted_poses.csv', ('stamp_ns','channel','reason','x','y','z','matrix'), accepted_poses)
    (out/'metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n', encoding='utf8')
    if expired:
        raise ValueError(f'{expired} expired heartbeats reported valid; see {out}')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path, help='新的评价目录')
    args = parser.parse_args()
    print(json.dumps(analyze(args.run, args.output), ensure_ascii=False))
