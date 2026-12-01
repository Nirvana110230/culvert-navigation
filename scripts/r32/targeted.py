"""复用 R3.1 原始时间、回包和最后可信检查点，复查定位状态门控。"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/r3'))
from state_iteration_replay import load_checkpoint, measured_poses, pair_times
from state_regression import binding, jsonl, known_cases, read
from localization_state import LocalizationState
from corridor_geometry import WallAtlas


def window(run, atlas):
    events=list(jsonl(run/'localization.jsonl'))
    initial=next(r for r in events if r['kind']=='initial')
    origin=initial['stamp_ns']
    entry=read(run/'entry_used.json')
    matches=[r for r in events if r['kind']=='match' and 729.7< (r['stamp_ns']-origin)/1e9 < 734.]
    checkpoint=matches[0]
    core=LocalizationState()
    core.atlas=atlas
    arrivals=pair_times(events,origin,729.6,736.)
    load_checkpoint(core,checkpoint,initial,entry['entries'],arrivals[checkpoint['stamp_ns']])
    core.trial=None
    pairs=measured_poses(run/'source_states.csv',np.array(entry['T_I_L']))
    timeline=sorted((wall,t,pairs[t][1]) for t,wall in arrivals.items() if t in pairs)
    trace=[]
    for r in matches[1:]:
        wall=r['monotonic_ns']/1e9
        for w,t,local in timeline:
            if w <= wall:
                core.note_pair(t,local,w)
        state=core.observe(r['stamp_ns'],r['scan_id'],r['local'],r['replies'],r['measurement_clock_ns'],wall,
                           r['scan_fingerprint'],r['predictions'],r['submitted_state'])
        trace.append(dict(seconds=(r['stamp_ns']-origin)/1e9,baseline=r['reason'],state=state['state'],
                          reason=state['reason'],votes=state['confirmations'],accepted=state['accepted'],
                          last_valid=state['last_valid_stamp_ns'],quality=state['candidates']))
        if state['accepted']:
            break  # Later baseline dispatches have different initial values and candidate counts.
    assert trace[-1]['accepted'] and 732. <= trace[-1]['seconds'] <= 733.4, trace
    return trace


def probes(run,atlas):
    rows=[]
    for item in read(run/'forensic_probes.json')['results']:
        r=item['reply']
        m=binding(r)
        c=LocalizationState()
        c.atlas=atlas
        c.bind(m,m['generation'],[dict(id='diagnostic',place_id='propagated',matrix=item['initial'])],
               r['source_frame'],'gicp')
        t=r['stamp_ns']
        local=np.array(r['local'])
        # Isolate the recovery gate at the historical submitted prediction,
        # even granting perfect odometry continuity and zero accumulated drift.
        c.note_pair(t,local,0.)
        c.last_trusted=dict(place_id='propagated',odometry=c.motion[-1],
                            correction=np.array(item['initial']) @ np.linalg.inv(local))
        predicted=np.array(item['initial'])
        row,b,issue=c._inspect('diagnostic',r,local,predicted,predicted,t,r['scan_id'])
        decision=issue or (c._recovery_gate(row,local,c.motion[-1],[row]) if row else r['reason'])
        rows.append(dict(stamp=t,backend=r['reason'],decision=decision or 'eligible_for_first_vote',
                         overlap=r['inlier_ratio'],rmse=r['rmse'],innovation=r['correction_translation_m']))
    assert rows[-2]['decision']=='insufficient_recovery_geometry'
    assert rows[-1]['decision']=='excessive_correction'
    return rows


def r2_recovery(evidence,known):
    """Grant the two legacy false accepts an uninterrupted anchor and try both drift budgets."""
    cases={r['case']:r for r in known['known_2m']}
    seeds={r['id']:r['initial'] for r in read(evidence/'fixture/dataset.json')['cases'] if r['id'] in cases}
    output=[]
    for row in jsonl(evidence/'evaluation/raw.jsonl'):
        if row.get('backend')!='gicp' or row.get('case') not in cases:
            continue
        key=row['case']
        r=row['replies'][0]
        m=binding(r)
        c=LocalizationState()
        local=np.array(r['local'])
        pred=np.array(seeds[key])
        c.bind(m,m['generation'],[dict(id=key,place_id='entry',matrix=pred)],r['source_frame'],'gicp')
        t=r['stamp_ns']
        c.note_pair(t,local,0.)
        q,b,issue=c._inspect(key,r,local,pred,pred,t,r['scan_id'])
        assert q is not None and not issue
        c.last_trusted=dict(place_id='entry',odometry=c.motion[-1],correction=pred @ np.linalg.inv(local))
        for path in (0.,25.):
            observed=dict(c.motion[-1],path=path)
            decision=c._recovery_gate(q,local,observed,[q])
            assert decision, 'unexpected admission of legacy wrong candidate'
            output.append(dict(case=key,hypothetical_path_m=path,error_m=cases[key]['translation_error_m'],
                               recovery_gate=decision,innovation_m=b['innovation_m']))
    return output


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('run','r2_evidence','output'):
        parser.add_argument(key,type=Path)
    a=parser.parse_args()
    sha=read(a.run/'entry_used.json')['map_sha256']
    atlas=WallAtlas(ROOT/'configs/corridor03_wall_axes.npz',sha)
    known=known_cases(a.r2_evidence)
    out=dict(window=window(a.run,atlas),probes=probes(a.run,atlas),r2=known,
             r2_recovery=r2_recovery(a.r2_evidence,known))
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print([(round(r['seconds'],2),r['reason'],r['votes']) for r in out['window']])
    print(out['probes'])
