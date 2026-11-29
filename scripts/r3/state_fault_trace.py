"""Inject controlled policy faults into a short, continuous archived GICP sequence."""
import argparse
import csv
import hashlib
from pathlib import Path
import json
import sys

import numpy as np

from state_regression import ROOT, binding, digest, jsonl
sys.path.insert(0,str(ROOT/'src/culvert_localization/scripts'))
from localization_state import LocalizationState


def run(out):
    directory=ROOT/'docs/R2_2026-11-25/evidence/joint_handheld_gicp_cT5oNdSd'
    source=directory/'frames.jsonl'
    records=list(jsonl(source))
    matches=[r for r in records if r['kind']=='match']
    anchor=next(r for r in records if r['kind']=='initial')
    core=LocalizationState()
    m=binding(matches[0]['result'])
    core.bind(m,m['generation'],[dict(id='archived_entry',place_id='same_bag',matrix=anchor['initial'])],
              anchor['source_frame'],anchor['backend'])
    core.note_pair(anchor['stamp_ns'],anchor['local'],anchor['monotonic_ns']/1e9)
    core.predictions(anchor['local'])
    trace=[]
    def save(event,i,r,state,now,wall,scan_hash):
        trace.append(dict(step=len(trace)+1,event=event,archive_match_index=i,scan_stamp_ns=r['stamp_ns'] if r else None,
                          scan_elapsed_s=round((r['stamp_ns']-matches[0]['stamp_ns'])/1e9,6) if r else None,
                          measurement_clock_ns=now,wall_elapsed_s=round(wall-matches[0]['monotonic_ns']/1e9,6),
                          scan_xyz_sha256=scan_hash,original_native_accepted=r['result']['accepted'] if r else None,
                          state=state['state'],reason=state['reason'],confirmations=state['confirmations'],
                          consecutive_failures=state['consecutive_failures'],last_trusted_stamp_ns=state['last_valid_stamp_ns'],
                          last_trusted_elapsed_s=round((state['last_valid_stamp_ns']-matches[0]['stamp_ns'])/1e9,6)
                          if state['last_valid_stamp_ns'] else None,
                          remaining_validity_s=round(state['remaining_validity_s'],6),publish_correction=state['accepted'],
                          localization_valid=state['localization_valid'],navigation_permit=state['navigation_permit']))
        assert not state['navigation_permit']
        return state
    def observe(i,event='archived',at=None,wall_at=None):
        r=matches[i]
        now=r['measurement_clock_ns'] if at is None else at
        wall=r['monotonic_ns']/1e9 if wall_at is None else wall_at
        raw=dict(r['result'])
        assert r['accepted'] and raw['accepted']
        if event=='injected_low_overlap':
            # Keep the recorded matrix and quality as provenance. Override only the
            # backend verdict fields to isolate state handling from matcher behavior.
            raw.update(accepted=False,reason='low_overlap',failed_gates=['low_overlap'])
        with np.load(directory/r['input_path'],allow_pickle=False) as data:
            sha=hashlib.sha256(np.ascontiguousarray(data['points']).view(np.uint8)).hexdigest()
            actual_seed={'archived_entry':data['initial'].tolist()}
        if event in ('archived','injected_low_overlap'):
            core.note_pair(r['stamp_ns'],r['local'],wall)
        state=core.observe(r['stamp_ns'],r['scan_id'],r['local'],{'archived_entry':raw},now,wall,sha,actual_seed)
        return save(event,i,r,state,now,wall,sha)
    def drop(event,i,offset_s):
        now=matches[i]['measurement_clock_ns']+round(offset_s*1e9)
        wall=matches[i]['monotonic_ns']/1e9+offset_s
        return save(event,None,None,core.tick(now,wall,False),now,wall,None)
    for i in range(3): state=observe(i)
    assert state['accepted']
    base_stamp=state['last_valid_stamp_ns']
    r=matches[2]
    duplicate=observe(2,'injected_duplicate',r['measurement_clock_ns']+10_000_000,r['monotonic_ns']/1e9+.01)
    assert duplicate['reason']=='duplicate_or_out_of_order_scan' and not duplicate['accepted']
    for i in range(3,6): state=observe(i,'injected_low_overlap')
    assert state['state']=='LOST' and state['last_valid_stamp_ns']==base_stamp
    recovered=[observe(i) for i in range(6,10)]
    assert [s['state'] for s in recovered]==['RECOVERING']*3+['TRACKING']
    assert all(s['last_valid_stamp_ns']==base_stamp and s['T_map_W'] is None for s in recovered[:3])
    assert recovered[-1]['accepted']
    brief=drop('injected_stream_stop_short',9,.12)
    assert brief['state']=='DEGRADED' and not brief['localization_valid']
    regained=[observe(i) for i in range(10,14)]
    assert [s['state'] for s in regained]==['DEGRADED']*3+['TRACKING']
    r=matches[13]
    stale=observe(2,'injected_late_old_scan',r['measurement_clock_ns']+20_000_000,r['monotonic_ns']/1e9+.02)
    assert stale['reason']=='stale_or_future_scan' and not stale['accepted']
    for i in range(14,17): state=observe(i)
    final_stamp=state['last_valid_stamp_ns']
    gap=drop('injected_stream_stop_long',16,3.0)
    assert gap['state']=='LOST' and not gap['bounded_recovery_eligible']
    resumed=observe(23)
    assert resumed['state']=='LOST' and resumed['last_valid_stamp_ns']==final_stamp and resumed['T_map_W'] is None
    csv_path=out/'state_fault_trace.csv'
    with csv_path.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(trace[0]))
        w.writeheader()
        w.writerows(trace)
    desc=dict(kind='offline controlled injection in a real archived sequence',source=str(source.relative_to(ROOT).as_posix()),
              source_jsonl_sha256=digest(source),source_map=m,trace_sha256=digest(csv_path),
              scan_origin='Exact NPZ XYZ payloads from the source run; every reused scan is identified by its hash.',
              injection='Three originally accepted replies get only accepted/reason/failed_gates overridden. Short and long stream stops are explicit calls on both clocks. Duplicate/late queries reuse the exact original scan.',
              recovery='Bounded automatic recovery consumes four new, unmodified archived replies. After long stream loss no new cue is supplied.',
              limitations='No rerun of GICP, no field fault, no measured absolute pose accuracy; historical submitted seeds are preserved.',
              rows=len(trace),first_recovery_s_measurement=(matches[9]['stamp_ns']-matches[5]['stamp_ns'])/1e9,
              first_recovery_s_wall=(matches[9]['monotonic_ns']-matches[5]['monotonic_ns'])/1e9,
              after_short_stop_s_wall=(matches[13]['monotonic_ns']-matches[9]['monotonic_ns'])/1e9-.12,
              correction_emissions=sum(r['publish_correction'] for r in trace),navigation_permit_true=0)
    with (out/'state_fault_trace.json').open('x',encoding='utf-8') as f:
        json.dump(desc,f,indent=2)
        f.write('\n')
    print(json.dumps({k:desc[k] for k in ('rows','first_recovery_s_measurement','first_recovery_s_wall','correction_emissions')}))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('existing_output_directory',type=Path)
    run(parser.parse_args().existing_output_directory)
