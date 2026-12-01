"""在板端用原 R3.1 冻结点云从最后可信检查点重新求解 6 秒，逐次反馈新校正。"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
R3=Path('/home/orangepi/culvert_navigation_ws/r3_20261129')
DATA=Path('/data/robot/navigation_dev/r3_20261129')
sys.path.insert(0,str(ROOT/'install/culvert_localization/lib/culvert_localization'))
from localization_state import LocalizationState
from localization_io import Server,map_request
from corridor_geometry import WallAtlas
from r3_workers import write_scan
sys.path.insert(0,str(ROOT/'scripts/r3'))
from state_iteration_replay import load_checkpoint,measured_poses


def run_window():
    run=DATA/'runs/round2_full_gicp_vFijKmXG'
    with (run/'localization.jsonl').open() as f:
        for l in f:
            r=json.loads(l)
            if r['kind']=='initial':
                initial=r
            if r['kind']=='match' and r['accepted']:
                checkpoint=r
    core=LocalizationState()
    meta=map_request(str(DATA/'map/manifest.json'))
    core.atlas=WallAtlas(ROOT/'configs/corridor03_wall_axes.npz',meta['sha256'])
    entry=json.loads((run/'entry_used.json').read_bytes())
    poses=measured_poses(run/'source_states.csv',np.array(entry['T_I_L']))
    origin=initial['stamp_ns']
    start=checkpoint['stamp_ns']
    assert 729.7<(start-origin)/1e9<729.9
    load_checkpoint(core,checkpoint,initial,entry['entries'],poses[start][0])
    core.trial=None
    high_rate=iter((t,w,p) for t,(w,p) in sorted(poses.items()) if t>start)
    next_pair=next(high_rate)
    with (run/'freeze/frames.csv').open() as f:
        samples=[r for r in csv.DictReader(f) if start<int(r['stamp_ns'])<=origin+round(736e9)]
    server=Server(str(R3/'install/culvert_registration/lib/culvert_registration/registration_server'))
    rows=[]
    try:
        loaded=server.transact(meta)
        assert loaded['ok'] and loaded['generation']==core.binding['generation']
        with TemporaryDirectory(dir='/dev/shm') as scratch:
            path=Path(scratch)/'scan.pcd'
            for row in samples:
                t=int(row['stamp_ns'])
                wall,local=poses[t]
                while next_pair[0]<=t:
                    s,w,p=next_pair
                    core.note_pair(s,p,w)
                    next_pair=next(high_rate)
                core.tick(t,wall)
                pred=core.predictions(local)
                submitted=core.state
                raw=(run/'freeze'/row['pcd']).read_bytes()
                header,marker,body=raw.partition(b'DATA binary\n')
                assert marker and b'FIELDS x y z intensity' in header and len(body)==int(row['points'])*16
                xyz=np.frombuffer(body,dtype='<f4').reshape(-1,4)[:,:3]
                xyz=np.ascontiguousarray(xyz[::max(1,math.ceil(len(xyz)/12000))])
                write_scan(path,xyz)
                digest=hashlib.sha256(xyz.tobytes()).hexdigest()
                before=time.monotonic()
                replies={}
                for key,seed in pred.items():
                    replies[key]=server.transact(dict(op='match',backend='gicp',threads=2,radius=8.,
                        budget_ms=500.,stamp_ns=t,scan_id=str(t),local=local.tolist(),initial=seed.tolist(),
                        scan_path=str(path),source_frame=core.source,generation=loaded['generation'],
                        map_id=meta['id'],version=meta['version'],sha256=meta['sha256'],target_frame=meta['frame']))
                delay=time.monotonic()-before
                limit=1.2 if len(pred)>1 else .5
                if delay>limit:
                    core.tick(t+round(delay*1e9),wall+delay)
                    core.no_result('match_timeout',t)
                    state=core.snapshot()
                else:
                    state=core.observe(t,str(t),local,replies,t+round(delay*1e9),wall+delay,digest,pred,submitted)
                rows.append(dict(seconds=(t-origin)/1e9,stamp_ns=t,scan_sha256=digest,group_ms=1000*delay,
                                 predicted={k:v.tolist() for k,v in pred.items()},local=local.tolist(),
                                 backend_reasons={k:r['reason'] for k,r in replies.items()},
                                 state=state['state'],reason=state['reason'],votes=state['confirmations'],
                                 accepted=state['accepted'],correction=state['T_map_W']))
    finally:
        server.close()
    return dict(run=run.name,from_trusted_stamp_ns=start,simulated_receipt='source wall + measured group time',
                samples=rows)


if __name__=='__main__':
    print(json.dumps(run_window(),allow_nan=False))
