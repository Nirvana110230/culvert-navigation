"""R3 state-policy regression using unmodified archived R2 native replies."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/culvert_localization/scripts'))
from localization_state import Gates, LocalizationState


def read(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            yield json.loads(line)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def binding(reply):
    return dict(id=reply['map_id'], version=reply['map_version'], sha256=reply['map_sha256'],
                frame=reply['target_frame'], generation=reply['generation'])


def describe(state):
    return {k:state[k] for k in ('state','reason','accepted','confirmations','groups','candidate_id',
                                 'last_valid_stamp_ns','localization_valid','navigation_permit','candidates')}


def challenge_group(rows, cases, backend, ids):
    base = rows[(backend,ids[0])]['replies'][0]
    primary = binding(base)
    entries, replies = [], {}
    for key in ids:
        case = cases[key]
        for idx, r in enumerate(rows[(backend,key)]['replies']):
            assert r['stamp_ns'] == base['stamp_ns'] and r['scan_id'] == base['scan_id']
            assert case['scan_sha256'] == cases[ids[0]]['scan_sha256']
            name = f'{key}/{idx}'
            replies[name] = r
            row = dict(id=name,place_id=case.get('place_id',key),matrix=case['candidates'][idx],binding=binding(r))
            if 'T_site_map' in case:
                primary_T_site = np.linalg.inv(np.asarray(cases[ids[0]]['T_site_map']))
                row['T_map_target'] = (primary_T_site @ case['T_site_map']).tolist()
            entries.append(row)
    core = LocalizationState()
    core.bind(primary,primary['generation'],entries,base['source_frame'],backend)
    t = base['stamp_ns']
    state = core.observe(t,base['scan_id'],base['local'],replies,t,0.,cases[ids[0]]['scan_sha256'])
    repeated = core.observe(t,base['scan_id'],base['local'],replies,t,.1,cases[ids[0]]['scan_sha256'])
    assert repeated['confirmations'] == state['confirmations'] and not repeated['accepted']
    return dict(cases=ids,backend=backend,stamp_ns=t,scan_sha256=cases[ids[0]]['scan_sha256'],
                raw_accepted=[r['accepted'] for r in replies.values()],
                surveyed_translation_error_m=[(rows[(backend,k)].get('site_error') or {}).get('translation_m') for k in ids],
                decision=describe(state),duplicate=describe(repeated))


def known_cases(evidence):
    challenge = evidence/'challenge'
    cases = {c['id']:c for c in read(challenge/'data/challenge.json')['cases']}
    rows = {(r['backend'],r['case']):r for r in jsonl(challenge/'raw.jsonl') if r['kind']=='single'}
    groups=[]
    for backend in ('icp','gicp'):
        for ids, expected in [(['site_A','site_B'],'ambiguous_places'),(['site_A','site_alias_A'],'confirming'),
                              (['site_B'],'confirming'),(['seam_all'],'ambiguous_places'),(['walls_x_0'],'weak_geometry')]:
            result=challenge_group(rows,cases,backend,ids)
            assert result['decision']['reason']==expected and not result['decision']['accepted'], (ids,result)
            groups.append(result)
    identifiers=('holdout_translation_2_40_1','holdout_combined_2_40_1')
    meta={c['id']:c for c in read(evidence/'fixture/dataset.json')['cases'] if c['id'] in identifiers}
    wrong=[]
    for item in jsonl(evidence/'evaluation/raw.jsonl'):
        if item.get('backend')!='gicp' or item.get('case') not in identifiers:
            continue
        key=item['case']
        raw=item['replies'][0]
        m=binding(raw)
        core=LocalizationState()
        core.bind(m,m['generation'],[dict(id='given_seed',place_id='known_entrance',
                                         matrix=meta[key]['initial'])],raw['source_frame'],'gicp')
        t=raw['stamp_ns']
        state=core.observe(t,raw['scan_id'],raw['local'],{'given_seed':raw},t,0.,meta[key]['scan_sha256'])
        assert raw['accepted'] and item['error']['translation_m']>1.9
        assert state['reason']=='entry_or_prediction_innovation' and not state['accepted']
        wrong.append(dict(case=key,stamp_ns=t,scan_sha256=meta[key]['scan_sha256'],raw_accepted=raw['accepted'],
                          translation_error_m=item['error']['translation_m'],rotation_error_deg=item['error']['rotation_deg'],
                          decision=describe(state)))
    assert len(wrong)==2 and wrong[0]['scan_sha256']==wrong[1]['scan_sha256']
    return dict(challenge=groups,known_2m=wrong)


def real_sequence(directory):
    log=directory/'frames.jsonl'
    records=list(jsonl(log))
    anchor=next(r for r in records if r['kind']=='initial')
    matches=[r for r in records if r['kind']=='match']
    m=binding(matches[0]['result'])
    c=LocalizationState()
    c.bind(m,m['generation'],[dict(id='recorded_entry',place_id='same_bag',matrix=anchor['initial'])],
           anchor['source_frame'],anchor['backend'])
    c.note_pair(anchor['stamp_ns'],anchor['local'],anchor['monotonic_ns']/1e9)
    c.predictions(anchor['local'])
    output=[]
    hashes=set()
    for r in matches:
        raw=r['result']
        with np.load(directory/r['input_path'],allow_pickle=False) as source:
            assert int(source['stamp_ns'])==r['stamp_ns']
            assert np.allclose(source['local'],r['local'],atol=1e-7,rtol=0)
            scan=hashlib.sha256(np.ascontiguousarray(source['points']).view(np.uint8)).hexdigest()
            submitted={'recorded_entry':source['initial'].tolist()}
        hashes.add(scan)
        wall=r['monotonic_ns']/1e9
        c.note_pair(r['stamp_ns'],r['local'],wall)
        if r['reason'] in ('match_timeout','input_stopped','stale_stamp'):
            c.tick(r['measurement_clock_ns'],wall)
            c.reject(r['reason'])
            state=c.snapshot(observation_reason=r['reason'])
        else:
            state=c.observe(r['stamp_ns'],r['scan_id'],r['local'],{'recorded_entry':raw},
                            r['measurement_clock_ns'],wall,scan,submitted)
        assert not state['navigation_permit']
        output.append(dict(stamp_ns=r['stamp_ns'],measurement_clock_ns=r['measurement_clock_ns'],
                           monotonic_ns=r['monotonic_ns'],scan_sha256=scan,
                           r2_accepted=r['accepted'],state=state['state'],reason=state['reason'],
                           accepted=state['accepted'],confirmations=state['confirmations']))
    assert any(r['accepted'] for r in output) and len(hashes)==len(output)
    first=next(i for i,r in enumerate(output) if r['accepted'])
    assert first>=2
    return dict(run=directory.name,source=str(log.relative_to(ROOT).as_posix()),source_sha256=digest(log),
                n=len(output),unique_scan_arrays=len(hashes),r2_accepted=sum(r['r2_accepted'] for r in output),
                r3_accepted=sum(r['accepted'] for r in output),states=dict(Counter(r['state'] for r in output)),
                first_confirmation_index_1based=first+1,
                first_confirmation_elapsed_measurement_s=(output[first]['stamp_ns']-output[0]['stamp_ns'])/1e9,
                first_confirmation_elapsed_wall_s=(output[first]['monotonic_ns']-output[0]['monotonic_ns'])/1e9,
                sequence=output)


def first_joint(e):
    """Three recorded native groups. Freshness and scan votes are preserved."""
    log=e/'first_joint_rejected.jsonl'
    config=e/'map_entry_second_multi.json'
    rows=list(jsonl(log))
    anchor=next(r for r in rows if r['kind']=='initial')
    m=read(e/'map_manifest.json')
    c=LocalizationState()
    c.bind(m,anchor['generation'],read(config)['entries'],anchor['source_frame'],anchor['backend'])
    c.note_pair(anchor['stamp_ns'],anchor['local'],anchor['monotonic_ns']/1e9)
    c.predictions(anchor['local'])
    checks=[]
    for r in rows:
        if r['kind']!='match': continue
        t=r['stamp_ns']
        wall=r['monotonic_ns']/1e9
        state=c.observe(t,r['scan_id'],r['local'],r['replies'],r['measurement_clock_ns'],wall,
                        r['scan_fingerprint'],r['predictions'])
        checks.append(dict(stamp_ns=t,end_to_end_ms=r['end_to_end_ms'],
                           age_s=(r['measurement_clock_ns']-t)/1e9,original_reason=r['reason'],new=describe(state)))
    assert len(checks)==3 and checks[0]['new']['reason']=='stale_or_future_scan'
    for i,row in enumerate(checks[1:],1):
        q={k['id']:k for k in row['new']['candidates']}
        assert row['new']['candidate_id']=='start_room_center' and row['new']['confirmations']==i
        assert q['start_room_offset']['state_gate_reason']=='entry_or_prediction_innovation'
        assert q['start_room_center']['state_gate_reason']=='passed' and not row['new']['accepted']
    return dict(source=log.name,source_sha256=digest(log),entry_sha256=digest(config),
                note='Only two fresh groups exist; the fix does not manufacture a third confirmation.',frames=checks)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    e=ROOT/'docs/R2_2026-11-25/evidence'
    sources=['challenge/raw.jsonl','challenge/data/challenge.json','evaluation/raw.jsonl','fixture/dataset.json']
    report=dict(protocol='R3 policy replay of archived R2 native results',gates=vars(Gates()),
                source_sha256={s:digest(e/s) for s in sources},
                limitations=['Known regression cases, no new holdout; the two 2 m cases share one physical scan.',
                             'Single incorrect geometry-only map is not uniquely identifiable.',
                             'Normal runs reuse R2 submitted initial poses; R3 does not rerun the matcher here.',
                             'Same-bag real trajectories have no external pose truth.'],
                **known_cases(e),first_joint=first_joint(ROOT/'docs/R3_2026-11-29/evidence'),
                real=[real_sequence(e/d) for d in
                    ('joint_static_gicp_4IyCXb2B','joint_handheld_gicp_cT5oNdSd')])
    with args.output.open('x',encoding='utf-8') as f:
        json.dump(report,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write('\n')
    for row in report['real']:
        print(row['run'],row['r3_accepted'],row['n'],row['states'])
    print('known cases',len(report['challenge']),len(report['known_2m']))


if __name__=='__main__':
    main()
