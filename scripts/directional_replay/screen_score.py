#!/usr/bin/env python3
"""Compare recorded input events using the same deterministic C++ qualification replay."""
import argparse
import json
from itertools import combinations
from pathlib import Path

import numpy as np
import pandas as pd


def clock_fit(events):
    clock = events.loc[events.kind == 'clock', ['mono_ns', 'stamp_ns']].to_numpy(dtype=np.int64)
    assert len(clock) > 1 and np.all(np.diff(clock[:, 0]) > 0) and np.all(np.diff(clock[:, 1]) >= 0)
    return clock


def align_local_inputs(keep, donor):
    """Reuse actual P1 and clock from keep, with donor fixes at their measured arrival clock."""
    own, other = clock_fit(keep), clock_fit(donor)
    a = keep.loc[keep.kind == 'local', 'stamp_ns'].to_numpy(dtype=np.int64)
    b = donor.loc[donor.kind == 'local', 'stamp_ns'].to_numpy(dtype=np.int64)
    assert np.array_equal(a, b), 'recorded P1 measurement sequence must agree'
    source = donor[donor.kind.isin(['full', 'directional'])].copy()
    arrivals = source.mono_ns.to_numpy(dtype=np.int64)
    received_clock = np.rint(np.interp(arrivals-other[0, 0], other[:, 0]-other[0, 0],
                                         other[:, 1]-other[0, 1])).astype(np.int64)
    received_clock += int(other[0, 1]-own[0, 1])
    assert received_clock.min() >= 0 and received_clock.max() <= own[-1, 1]-own[0, 1], (
        'both captures must cover every reused fix arrival on the measurement clock')
    unique_clock, first = np.unique(own[:, 1]-own[0, 1], return_index=True)
    out_mono = np.rint(np.interp(received_clock, unique_clock, own[first, 0]-own[0, 0])).astype(np.int64) + own[0, 0]
    source['mono_ns'] = out_mono
    source['clock_ns'] = np.rint(np.interp(out_mono-own[0, 0], own[:, 0]-own[0, 0],
                                         own[:, 1]-own[0, 1])).astype(np.int64) + own[0, 1]
    return pd.concat([keep[keep.kind.isin(['clock', 'local'])], source], ignore_index=True).sort_values(
        'mono_ns', kind='stable')


def overlap(start, end, windows):
    if end <= start:
        return 0
    i = np.searchsorted(windows[:, 1], start, side='right')
    j = np.searchsorted(windows[:, 0], end, side='left')
    return int(np.maximum(0, np.minimum(windows[i:j, 1], end)-np.maximum(windows[i:j, 0], start)).sum())


def spans(frame, clock):
    wall = frame.mono_ns.to_numpy(dtype=np.int64)
    states = frame.eligible.to_numpy(dtype=np.int8).astype(bool)
    ns = np.rint(np.interp(wall-clock[0, 0], clock[:, 0]-clock[0, 0], clock[:, 1]-clock[0, 1])).astype(
        np.int64) + clock[0, 1]
    change = np.r_[0, np.flatnonzero(states[1:] != states[:-1])+1]
    return [(int(ns[index]), int(ns[end]), bool(states[index]))
            for index, end in zip(change, np.r_[change[1:], len(ns)-1]) if ns[index]<ns[end]]


def pose_errors(path, ref):
    pose = pd.read_csv(path)
    q = pose.loc[pose.eligible.astype(bool), ['stamp_ns', 'x', 'y', 'z']].merge(
        ref[['stamp_ns', 'ref_x', 'ref_y', 'ref_z']], on='stamp_ns', how='inner', validate='one_to_one')
    q['horizontal_m'] = np.hypot(q.x-q.ref_x, q.y-q.ref_y)
    return pose, q.set_index('stamp_ns').horizontal_m


def analyze(label, events, states_file, poses_file, windows, reference, focus):
    clock = clock_fit(events)
    frame = pd.read_csv(states_file)
    times = spans(frame, clock)
    route_begin, route_end = windows[0, 0], windows[-1, 1]
    motion = int((windows[:, 1]-windows[:, 0]).sum())
    active = sum(overlap(a, b, windows) for a, b, eligible in times if eligible)
    invalid = [(max(a, route_begin), min(b, route_end)) for a, b, eligible in times
               if not eligible and b>route_begin and a<route_end]
    stop_motion = [(a, b) for a, b in invalid if overlap(a, b, windows)]
    assert all(a < b for a, b in invalid)
    pose, error = pose_errors(poses_file, reference)
    last = frame.iloc[-1]
    results = dict(profile=label, scope='recorded timing C++ core screening',
                   motion_s=motion/1e9, motion_eligible_s=active/1e9, motion_eligible_pct=100*active/motion,
                   route_stops=len(invalid), moving_stops=len(stop_motion),
                   route_stop_s=sum(b-a for a,b in invalid)/1e9,
                   motion_stop_s=sum(overlap(a,b,windows) for a,b in invalid)/1e9,
                   longest_moving_stop_s=max((b-a for a,b in stop_motion),default=0)/1e9,
                   full_applied=int(last.full_applied), directional_applied=int(last.directional_applied),
                   rejected_local=int(last.rejected_local), projected_poses=len(pose),
                   eligible_exact_poses=len(error),
                   horizontal_p95_m=float(error.quantile(.95)) if len(error) else None,
                   horizontal_max_m=float(error.max()) if len(error) else None)
    rows = []
    for event in focus.itertuples():
        a, b = int(event.start_ns), int(event.end_ns)
        good = sum(max(0, min(b,end)-max(a,start)) for start,end,eligible in times if eligible)
        bad = max((max(0,min(b,end)-max(a,start)) for start,end,eligible in times if not eligible),default=0)
        rows.append(dict(profile=label,event=event.event_id,start_ns=a,end_ns=b,
                         valid_s=good/1e9,longest_overlap_without_qualification_s=bad/1e9))
    return results, rows, error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    align = sub.add_parser('align')
    align.add_argument('clock_and_p1', type=Path)
    align.add_argument('fixes', type=Path)
    align.add_argument('output', type=Path)
    score = sub.add_parser('score')
    score.add_argument('--window', type=Path, required=True)
    score.add_argument('--reference', type=Path, required=True)
    score.add_argument('--focus', type=Path, required=True)
    score.add_argument('--output', type=Path, required=True)
    score.add_argument('--compare', nargs=4, action='append', metavar=('LABEL','EVENTS','STATES','POSES'), required=True)
    args = parser.parse_args()
    if args.command == 'align':
        keep = pd.read_csv(args.clock_and_p1, dtype=str, keep_default_na=False)
        donor = pd.read_csv(args.fixes, dtype=str, keep_default_na=False)
        for frame in (keep, donor):
            for name in ('mono_ns','stamp_ns','clock_ns'):
                frame[name] = frame[name].astype(np.int64)
        align_local_inputs(keep, donor).to_csv(args.output,index=False,lineterminator='\n')
        return
    windows = pd.read_csv(args.window)[['start_ns','end_ns']].to_numpy(dtype=np.int64)
    reference = pd.read_csv(args.reference, usecols=['stamp_ns','ref_x','ref_y','ref_z'])
    focus = pd.read_csv(args.focus)
    results, focused, errors = [], [], {}
    for label, events, states, poses in args.compare:
        stream = pd.read_csv(events, usecols=['mono_ns','kind','stamp_ns'])
        result, rows, error = analyze(label, stream, states, poses, windows, reference, focus)
        results.append(result)
        focused.extend(rows)
        errors[label] = error
    args.output.mkdir(parents=True,exist_ok=True)
    pd.DataFrame(results).to_csv(args.output/'core_screen.csv',index=False,lineterminator='\n')
    pd.DataFrame(focused).to_csv(args.output/'core_screen_focus.csv',index=False,lineterminator='\n')
    pairs = []
    for left, right in combinations(errors, 2):
        paired = pd.concat([errors[left], errors[right]], axis=1, join='inner')
        if not paired.empty:
            left_p95, right_p95 = paired.quantile(.95).to_numpy()
            pairs.append(dict(left=left,right=right,stamps=len(paired),
                              left_horizontal_p95_m=left_p95,right_horizontal_p95_m=right_p95))
    pd.DataFrame(pairs).to_csv(args.output/'core_screen_pairwise.csv',index=False,lineterminator='\n')
    shared = pd.concat(errors,axis=1,join='inner')
    (args.output/'core_screen_common.json').write_text(json.dumps(
        {'n':len(shared),'horizontal_p95_m':shared.quantile(.95).to_dict() if len(shared) else {}},
        indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(pd.DataFrame(results).to_string(index=False))


if __name__ == '__main__':
    main()
