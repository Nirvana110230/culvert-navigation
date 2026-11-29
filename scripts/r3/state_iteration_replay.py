"""Replay measured failure windows from their last recorded TRACKING checkpoints."""
import argparse
import csv
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from state_regression import ROOT, binding, digest, jsonl, read
from localization_io import pose_matrix, se3
from localization_state import LocalizationState, delta


def measured_poses(path, extrinsic):
    poses={}
    with path.open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            quat=SimpleNamespace(**{k:float(row['q'+k]) for k in 'xyzw'})
            xyz=SimpleNamespace(**{k:float(row['t'+k]) for k in 'xyz'})
            poses[int(row['stamp_ns'])]=(float(row['wall_monotonic_s']),
                                        pose_matrix(SimpleNamespace(orientation=quat,position=xyz)) @ extrinsic)
    return poses


def pair_times(rows, origin, start, end):
    """R3 exact-pair completion evidenced by the following ready-slot replacement."""
    outcomes=sorted((r for r in rows if r['kind']=='submit' or
                     (r['kind']=='drop' and r['reason'] in ('newer_complete_pair','observation_expired'))),
                    key=lambda r:r['stamp_ns'])
    arrivals={}
    for old,new in zip(outcomes,outcomes[1:]):
        if old['reason']=='newer_complete_pair' and new['stamp_ns']>old['stamp_ns']:
            arrivals[new['stamp_ns']]=old['monotonic_ns']/1e9
    for r in rows:
        if r['kind']=='match':
            arrivals[r['stamp_ns']]=r['monotonic_ns']/1e9-r['end_to_end_ms']/1000.
    return {s:w for s,w in arrivals.items() if start-.01 <= (s-origin)/1e9 <= end+.6}


def load_checkpoint(core,r,initial,entries,checkpoint_wall):
    """Restore the documented last trusted estimate, with no synthesized positive votes."""
    assert r['accepted'] and r['state']=='TRACKING' and r['last_valid_stamp_ns']==r['stamp_ns']
    raw=r['replies'][r['candidate_id']]
    m=binding(raw)
    core.bind(m,m['generation'],entries,r['source_frame'],r['backend'],r['cue_id'])
    core.predictions(initial['local'])
    t=r['stamp_ns']
    core.note_pair(t,r['local'],checkpoint_wall)
    core.tick(r['measurement_clock_ns'],r['monotonic_ns']/1e9)
    accepted=se3(r['T_map_source'])
    corr=se3(r['T_map_W'])
    assert np.allclose(corr @ se3(r['local']),accepted,atol=1e-4,rtol=0)
    # Both same-place starts were confirmed by the original acquisition. A
    # tracking-only row shows the single requested representative in its group.
    record=dict(id=r['candidate_id'],place_id=r['place_id'],pose=accepted,correction=corr,
                aliases=[e['id'] for e in entries if e['place_id']==r['place_id']],
                stamp=t,local=se3(r['local']),odometry=core.motion[-1])
    core.trusted=core.trial=core.last_trusted=core.candidate=record
    core.state,core.reason,core.votes='TRACKING','confirmed',r['confirmations']
    core.last_seen=core.last_valid=core.begin_stamp=core.sequence_start=t
    core.valid_wall=core.begin_wall=core.confirm_last_wall=r['monotonic_ns']/1e9


def episode(path,pose_rows,entries,start,end,cross_run_motion):
    rows=list(jsonl(path))
    initial=next(r for r in rows if r['kind']=='initial')
    origin=initial['stamp_ns']
    matches=[r for r in rows if r['kind']=='match' and start-.1<(r['stamp_ns']-origin)/1e9<end]
    checkpoint=matches[0]
    prior_acquisition=next(r for r in rows if r['kind']=='match' and r.get('accepted'))
    assert set(next(group for group in prior_acquisition['groups'] if prior_acquisition['candidate_id'] in group)) == {e['id'] for e in entries}
    arrivals=pair_times(rows,origin,start,end)
    verified=0
    max_dm=max_da=0.
    for r in matches:
        if r['stamp_ns'] in pose_rows:
            _,pose=pose_rows[r['stamp_ns']]
            dm,da=delta(pose,se3(r['local']))
            max_dm,max_da=max(max_dm,dm),max(max_da,da)
            assert dm<1e-5 and da<1e-4
            verified+=1
    assert verified==len(matches)
    if cross_run_motion:
        # The source CSV is from the other run. Reuse only equal measurement
        # stamps. Wall times come from this window's own exact-pair events.
        timeline=sorted((w,s,pose_rows[s][1]) for s,w in arrivals.items() if s in pose_rows)
        method='same measurement pose on repeat replay, own run ready-slot replacement or end-to-end arrival wall time'
    else:
        timeline=sorted((w,s,p) for s,(w,p) in pose_rows.items() if start-.01<=(s-origin)/1e9<=end+.6)
        method='own run high-rate source-state receipts, checked against matched scan local matrices'
    core=LocalizationState()
    load_checkpoint(core,checkpoint,initial,entries,arrivals[checkpoint['stamp_ns']])
    processed=checkpoint['stamp_ns']
    def advance(wall):
        nonlocal processed
        for when,s,p in timeline:
            if s>processed and when<=wall+1e-8:
                core.note_pair(s,p,when)
                processed=s
    trace=[]
    for r in matches[1:]:
        wall=r['monotonic_ns']/1e9
        advance(wall)
        state=core.observe(r['stamp_ns'],r['scan_id'],r['local'],r['replies'],r['measurement_clock_ns'],
                           wall,r['scan_fingerprint'],r['predictions'])
        trace.append(dict(stamp_ns=r['stamp_ns'],elapsed_s=(r['stamp_ns']-origin)/1e9,
                          native_results={k:v['reason'] for k,v in r['replies'].items()},original_state=r['state'],
                          original_reason=r['reason'],new_state=state['state'],new_reason=state['reason'],
                          confirmations=state['confirmations'],last_trusted_stamp_ns=state['last_valid_stamp_ns'],
                          correction_emitted=state['accepted'],localization_valid=state['localization_valid'],
                          navigation_permit=state['navigation_permit'],timing_s=(r['measurement_clock_ns']-r['stamp_ns'])/1e9,
                          quality=[{k:v for k,v in q.items() if k in ('id','state_gate_reason','innovation_m',
                              'innovation_deg','motion_residual_m','motion_residual_deg','recovery_sample_path_m',
                              'recovery_sample_turn_deg','recovery_receipt_path_m','recovery_receipt_turn_deg')}
                              for q in state['candidates']]))
    if cross_run_motion:
        transition=next(r for r in rows if r['kind']=='transition' and r['reason']=='observation_expired' and
                        196.<(r['measurement_clock_ns']-origin)/1e9<196.5)
        wall=transition['monotonic_ns']/1e9
        advance(wall)
        s=core.tick(transition['measurement_clock_ns'],wall)
        trace.append(dict(elapsed_s=(transition['measurement_clock_ns']-origin)/1e9,original_state='LOST',
                          original_reason='observation_expired',new_state=s['state'],new_reason=s['reason'],
                          confirmations=s['confirmations'],last_trusted_stamp_ns=s['last_valid_stamp_ns'],
                          cumulative_motion_since_trusted_m=core.motion[-1]['path']-core.last_trusted['odometry']['path'],
                          correction_emitted=s['accepted'],localization_valid=s['localization_valid'],navigation_permit=False))
        assert [r['confirmations'] for r in trace]==[0,0,1,2,3,3]
        assert all(s['new_state']=='DEGRADED' for s in trace) and trace[-1]['new_reason']=='confirming'
    else:
        assert [r['confirmations'] for r in trace]==[0,1] and trace[-1]['new_state']=='DEGRADED'
        q=next(r for r in trace[-1]['quality'] if r.get('state_gate_reason')=='passed')
        assert q['recovery_sample_turn_deg']<40.<q['recovery_receipt_turn_deg']
        assert q['motion_residual_m']<.02 and q['motion_residual_deg']<.2
    assert all(r['last_trusted_stamp_ns']==checkpoint['stamp_ns'] and not r['correction_emitted'] and
               not r['localization_valid'] and not r['navigation_permit'] for r in trace)
    return dict(log=path.name,log_sha256=digest(path),checkpoint_stamp_ns=checkpoint['stamp_ns'],
                checkpoint_elapsed_s=(checkpoint['stamp_ns']-origin)/1e9,checkpoint_accepted_original=True,
                motion_time_basis=method,verified_match_poses=verified,max_crosscheck_translation_m=max_dm,
                max_crosscheck_rotation_deg=max_da,trace=trace)


def cold_episode(path,pose_rows,entries):
    rows=list(jsonl(path))
    initial=next(r for r in rows if r['kind']=='initial')
    origin=initial['stamp_ns']
    matches=[r for r in rows if r['kind']=='match' and 267.7<(r['stamp_ns']-origin)/1e9<269.7]
    assert len(matches)==4
    for r in matches:
        dm,da=delta(pose_rows[r['stamp_ns']][1],se3(r['local']))
        assert dm<1e-5 and da<1e-4
        assert all(v['stamp_ns']==r['stamp_ns'] and v['scan_id']==r['scan_id'] for v in r['replies'].values())
    arrivals=pair_times(rows,origin,267.7,270.5)
    timeline=sorted((w,t,pose_rows[t][1]) for t,w in arrivals.items() if t in pose_rows)
    c=LocalizationState()
    checkpoint=matches[0]
    load_checkpoint(c,checkpoint,initial,entries,arrivals[checkpoint['stamp_ns']])
    processed=checkpoint['stamp_ns']
    trace=[]
    pending=None
    for r in rows:
        if r['monotonic_ns']<=checkpoint['monotonic_ns'] or r['monotonic_ns']>matches[-1]['monotonic_ns']:
            continue
        wall,now=r['monotonic_ns']/1e9,r['measurement_clock_ns']
        for when,t,mat in timeline:
            if processed<t and when<=wall+1e-8:
                c.note_pair(t,mat,when)
                processed=t
        if r['kind']=='submit':
            pending=r['stamp_ns']
        if r['kind']=='transition' and r['reason']=='observation_expired':
            s=c.tick(now,wall,pending_stamp=pending)
            trace.append(dict(kind='timer',elapsed_s=(now-origin)/1e9,original_reason=r['reason'],
                              new_reason=s['reason'],new_state=s['state'],votes=s['confirmations'],
                              last_valid_stamp_ns=s['last_valid_stamp_ns'],correction_emitted=s['accepted']))
        if r['kind']!='match': continue
        phase='TRACKING' if len(r['predictions'])==1 else 'DEGRADED'
        limit=c.result_max_age(phase!='TRACKING')
        stamp=r['stamp_ns']
        if r['reason']=='match_timeout':
            c.tick(now,wall,pending_stamp=stamp)
            c.no_result('match_timeout',stamp)
            s=c.snapshot()
        else:
            s=c.observe(stamp,r['scan_id'],r['local'],r['replies'],now,wall,r['scan_fingerprint'],r['predictions'],phase)
        pending=None
        candidates=[]
        for name,raw in r['replies'].items():
            brief=next((v for v in s['candidates'] if v['id']==name),{})
            candidates.append(dict(id=name,backend_accepted=raw['accepted'],backend_reason=raw['reason'],
                                   worker_ms=raw['elapsed_ms'],rmse_m=raw['rmse'],inlier_ratio=raw['inlier_ratio'],
                                   weak_ratio=raw['weak_ratio'],weak_ratio_se3=raw['weak_ratio_se3'],
                                   weak_axes=brief.get('weak_axes'),innovation_m=brief.get('innovation_m'),
                                   innovation_deg=brief.get('innovation_deg'),motion_residual_m=brief.get('motion_residual_m'),
                                   motion_residual_deg=brief.get('motion_residual_deg'),state_gate=brief.get('state_gate_reason')))
        trace.append(dict(kind='match',elapsed_s=(stamp-origin)/1e9,stamp_ns=stamp,original_reason=r['reason'],
                          new_reason=s['reason'],new_state=s['state'],votes=s['confirmations'],selected=s['candidate_id'],
                          age_s=(now-stamp)/1e9,age_limit_s=limit,end_to_end_ms=r['end_to_end_ms'],
                          group_budget_ms=500. if phase=='TRACKING' else 1200.,candidates=candidates,
                          last_valid_stamp_ns=s['last_valid_stamp_ns'],correction_emitted=s['accepted'],
                          localization_valid=s['localization_valid'],navigation_permit=s['navigation_permit']))
    observed=[r for r in trace if r['kind']=='match']
    assert observed[0]['new_reason']=='match_timeout' and observed[0]['end_to_end_ms']>500.
    assert [r['votes'] for r in observed]==[0,1,2]
    assert all(.75<r['age_s']<1.10 and r['end_to_end_ms']<1200. and all(q['backend_accepted'] and q['worker_ms']<500.
               for q in r['candidates']) for r in observed[1:])
    assert all(r['last_valid_stamp_ns']==checkpoint['stamp_ns'] and not r['correction_emitted'] for r in trace)
    return dict(log=path.name,log_sha256=digest(path),checkpoint_stamp_ns=checkpoint['stamp_ns'],
                verified_same_stamp_poses=len(matches),trace=trace)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    args=p.parse_args()
    e=ROOT/'docs/R3_2026-11-29/evidence'
    d=ROOT/'artifacts/R3_2026-11-29/iterations'
    config=e/'map_entry_second_multi.json'
    cfg=read(config)
    source=d/'source_states.csv'
    poses=measured_poses(source,se3(cfg['T_I_L']))
    report=dict(kind='conditional replay of measured windows from original trusted checkpoints',
                source_states_sha256=digest(source),entry_sha256=digest(config),
                source_states_rows=len(poses),window_193=episode(d/'window_lost.jsonl',poses,cfg['entries'],193.1,196.3,True),
                turn_176=episode(d/'turn_lost.jsonl',poses,cfg['entries'],176.1,177.1,False),
                cold_268=cold_episode(d/'cold_groups_lost.jsonl',poses,cfg['entries']),
                limit='These archived failure windows end before a fourth new qualifying match. Full re-lock requires a subsequent full replay.')
    with args.output.open('x',encoding='utf-8') as f:
        json.dump(report,f,indent=2)
        f.write('\n')
    for key in ('turn_176','window_193'):
        print(key,[(r['new_state'],r['confirmations']) for r in report[key]['trace']])
    print('cold_268',[(r['new_state'],r['votes']) for r in report['cold_268']['trace']])


if __name__=='__main__':
    main()
