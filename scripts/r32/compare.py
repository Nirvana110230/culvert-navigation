"""同刻可信解、真实发布的失效区间、路段覆盖与两个版本的联合运行开销。"""
import argparse
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/r31'))
from route_data import (Regions,color_cloud,delta,interpolate,matrices,poses_and_reference,read,
                        read_csv,stats,write_csv,write_json)
from analyze import result_for
from figures import configure,plt


def episodes(out):
    spans=read_csv(out/'states.csv')
    seen=False
    current=None
    lost=[]
    for r in spans:
        start,end=float(r['start_s']),float(r['end_s'])
        if r['valid']=='True':
            if current:
                current.update(recovered=True,end_s=start,duration_s=start-current['start_s'])
                lost.append(current)
                current=None
            seen=True
        elif seen:
            if not current:
                current=dict(start_s=start,states=[],first_reason=r['entry_reason'])
            if r['state'] not in current['states']:
                current['states'].append(r['state'])
            current.update(recovered=False,end_s=end,duration_s=end-current['start_s'])
    if current:
        lost.append(current)
    return lost


def comparison_grid(old,new,new_view,run):
    old_rows=read_csv(old/'trusted_comparison.csv')
    new_rows=read_csv(new/'trusted_comparison.csv')
    lookup={int(r['stamp_ns']):int(r['block']) for r in new_rows}
    st,pose=matrices(new_view/'02_gicp_trusted.tum')
    st=np.array(st,dtype=np.int64)
    chosen=np.array([int(t) in lookup for t in st])
    st,pose=st[chosen],pose[chosen]
    block=np.array([lookup[int(x)] for x in st])
    ts=np.array([int(r['stamp_ns']) for r in old_rows],dtype=np.int64)
    newer,ok=interpolate(st,pose,ts,1.25)
    right=np.clip(np.searchsorted(st,ts),1,len(st)-1)
    exact=(st[right]==ts)|(st[right-1]==ts)
    ok &= exact | (block[right]==block[right-1])
    _,_,_,rns,ref,_=poses_and_reference(run)
    expected,inside=interpolate(rns,ref,ts)
    axes=Regions(rns,ref).definition[1]
    xyz,pos,yaw,rot=delta(newer,expected)
    result=[]
    for i in np.flatnonzero(ok&inside):
        r=old_rows[i]
        row=dict(stamp_ns=int(ts[i]),seconds=float(r['seconds']),region=r['region'],exact=bool(exact[i]),
                 old_position_m=float(r['gicp_m']),new_position_m=pos[i],
                 old_yaw_deg=float(r['yaw_deg']),new_yaw_deg=yaw[i],
                 old_orientation_deg=float(r['orientation_deg']),new_orientation_deg=rot[i])
        if r['region'] in axes:
            a=axes[r['region']][2]
            row.update(old_along_m=float(r['along_m']),new_along_m=xyz[i,:2]@a,
                       old_lateral_m=float(r['lateral_m']),new_lateral_m=xyz[i,:2]@[-a[1],a[0]])
        result.append(row)
    return result


def common_stats(common):
    out={}
    for key,rows in [('exact',[r for r in common if r['exact']]),('including_interpolation',common)]:
        out[key]={'samples':len(rows)}
        for version in ('old','new'):
            out[key][version]={metric:stats(abs(r[version+'_'+metric]) for r in rows if version+'_'+metric in r)
                               for metric in ('position_m','along_m','lateral_m','yaw_deg','orientation_deg')}
    return out


def axis_summary(run,out):
    matches={int(r['stamp_ns']):r for r in read_csv(out/'all_matches.csv')}
    raw=[]
    failure_window=[]
    origin=read(out/'metrics.json')['origin_ns']
    with (run/'localization.jsonl').open(encoding='utf8') as log:
        for line in log:
            row=json.loads(line)
            if row['kind']!='match':
                continue
            record=matches[row['stamp_ns']]
            name,_,q=result_for(row)
            elapsed=(row['stamp_ns']-origin)/1e9
            if 728.5<=elapsed<=736.5:
                failure_window.append(dict(seconds=elapsed,stamp_ns=row['stamp_ns'],state=row['state'],
                    reason=row['reason'],trusted=row['accepted'],last_valid_ns=row['last_valid_stamp_ns'],
                    votes=row['confirmations'],solver_starts=len(row['replies']),seed=name,
                    restart=bool(q.get('sequence_restarted')),sequence_step_m=q.get('sequence_step_m'),
                    sequence_span_m=q.get('sequence_span_m'),anchor_residual_m=q.get('anchor_residual_m'),
                    axis_deg=q.get('axis_yaw_in_map_deg'),backend=record['backend_reason']))
            if 'target_axis_deg' not in q:
                continue
            raw.append(dict(stamp_ns=row['stamp_ns'],seconds=float(record['seconds']),region=record['region'],
                            name=name,state=row['state'],axis_source=q['axis_source'],resolved=q['corridor_resolved'],
                            axis_deg=q['axis_yaw_in_map_deg'],scan_axis_deg=q['scan_axis_deg'],
                            map_wall_concentration=q['map_wall_concentration'],
                            angle_to_route_deg=float(record['axis_mismatch_deg']) if record['axis_mismatch_deg'] else None,
                            longitudinal=q['marginal_ratio']['longitudinal'],lateral=q['marginal_ratio']['lateral'],
                            yaw=q['marginal_ratio']['yaw']))
    write_csv(out/'online_axes.csv',raw)
    write_csv(out/'main_window.csv',failure_window)
    summary={}
    for reg in sorted({r['region'] for r in raw}):
        data=[r for r in raw if r['region']==reg]
        resolved=[r for r in data if r['resolved']]
        summary[reg]=dict(n=len(data),resolved=len(resolved),source=dict(Counter(r['axis_source'] for r in data)),
                          angle_to_route_resolved_deg=stats(r['angle_to_route_deg'] for r in resolved),
                          longitudinal=stats(r['longitudinal'] for r in resolved),
                          lateral=stats(r['lateral'] for r in resolved))
    return summary


def resource_windows(run):
    system=[json.loads(l) for l in (run/'system.jsonl').read_text().splitlines()]
    workers=read_csv(run/'worker_player.csv')
    windows={}
    for key,lo,hi in [('early',30,710),('late',760,1805)]:
        rr=[r for r in system if lo<=r['wall_s']<=hi]
        board=stats(100*(1-(b['idle_ticks']-a['idle_ticks'])/(b['cpu_ticks']-a['cpu_ticks']))
                    for a,b in pairwise(rr) if b['cpu_ticks']>a['cpu_ticks'])
        proc={}
        for role in ('mapper','localizer','registration_server'):
            if role=='registration_server':
                samples=[(float(r['elapsed_s']),float(r['cpu_s']),float(r['rss_mib'])) for r in workers
                         if r['role']==role and lo<=float(r['elapsed_s'])<=hi]
            else:
                samples=[(r['wall_s'],r['processes'][role]['cpu_s'],r['processes'][role]['rss_kib']/1024)
                         for r in rr if role in r['processes']]
            proc[role]=dict(cpu=stats(100*(b[1]-a[1])/(b[0]-a[0]) for a,b in pairwise(samples)),
                            rss=stats(r[2] for r in samples))
        windows[key]=dict(board_cpu=board,processes=proc,temp=stats(r['temp_c'] for r in rr))
    return dict(windows=windows,temp=stats(r['temp_c'] for r in system),
                min_available_gib=min(r['available_kib']/2**20 for r in system),
                frontend_ms=stats(float(r['processing_ms']) for r in read_csv(run/'Log/processing.csv')))


def plot(new,old,regions,common):
    configure()
    fig,ax=plt.subplots(3,1,figsize=(12.5,9.4),layout='constrained',
                        gridspec_kw={'height_ratios':[1,1.15,1.5]})
    colors=('#836d9f','#137d79')
    for i,(out,name,color) in enumerate([(old,'R3.1',colors[0]),(new,'R3.2',colors[1])]):
        spans=read_csv(out/'states.csv')
        valid=[(float(r['start_s']),float(r['duration_s'])) for r in spans if r['valid']=='True']
        ax[0].broken_barh(valid,(i+.14,.45),facecolor=color)
    ax[0].set(yticks=[.37,1.37],yticklabels=['R3.1','R3.2'],xlim=(0,1835),ylim=(-.05,1.8),
              xlabel='距首个源扫描的测量时间（s）',title='发布的地图定位有效区间')
    ax[0].axvline(733.8,ls='--',lw=.8,c='#785342')
    ax[0].text(741,.69,'R3.1 最终失锁',fontsize=8,color='#785342')
    names=['main','upper','lower_mid','lower_e','lower_n','start_room_3m']
    x=np.arange(len(names))
    for i,(v,col) in enumerate(zip(('old','new'),colors)):
        ax[1].bar(x+(i-.5)*.34,[100*regions[k][v+'_ratio'] for k in names],.33,
                  color=col,label=('R3.1','R3.2')[i])
    ax[1].set(xticks=x,xticklabels=[regions[k]['name'] for k in names],ylabel='可用时间占比（%）',ylim=(0,105))
    ax[1].legend(ncol=2,loc='upper center',bbox_to_anchor=(.5,1.16))
    for v,col,name in [('old',colors[0],'R3.1'),('new',colors[1],'R3.2')]:
        rr=[r for r in common if r['exact']]
        ax[2].scatter([r['seconds'] for r in rr],[r[v+'_position_m'] for r in rr],s=9,alpha=.7,c=col,
                      linewidths=0,label=name)
    ax[2].set(xlabel='同一真实扫描时刻（s）',ylabel='与结构后验的位置差（m）',
              title='两版均发布可信位姿的精确同戳扫描')
    ax[2].legend(ncol=2)
    fig.savefig(new/'08_versions.png',dpi=165)
    plt.close(fig)


def compare(run,out,viewer,old,baseline_run):
    m0,m1=read(old/'metrics.json'),read(out/'metrics.json')
    assert (m0['first_imu_ns'],m0['last_imu_ns'],m0['map_sha256'])==(m1['first_imu_ns'],m1['last_imu_ns'],m1['map_sha256'])
    common=comparison_grid(old,out,viewer,run)
    write_csv(out/'common_trusted.csv',common)
    with (baseline_run/'localization.jsonl').open(encoding='utf8') as f:
        previous=[np.array(r['T_map_source'])[:3,3] for l in f if (r:=json.loads(l))['kind']=='match' and r['accepted']]
    assert len(previous)==m0['valid_updates']
    color_cloud(viewer/'04_r31_trusted_blue.pcd',[(np.array(previous),(46,94,179))])
    version={}
    for name,folder,rundir,metrics in [('old',old,baseline_run,m0),('new',out,run,m1)]:
        windows=episodes(folder)
        write_csv(out/('interruptions_'+name+'.csv'),windows)
        recovered=[r for r in windows if r['recovered']]
        version[name]=dict(interruptions=len(windows),recovered=len(recovered),
                           reached_lost=sum('LOST' in r['states'] for r in windows),
                           lost_and_recovered=sum('LOST' in r['states'] for r in recovered),
                           recovery_s=stats(r['duration_s'] for r in recovered),
                           terminal=next((r for r in windows if not r['recovered']),None),
                           resources=resource_windows(rundir))
    regions={k:dict(name=m1['route_names'][k],old_ratio=r['valid_s']/r['total_s'],
                    new_ratio=m1['route_coverage'][k]['valid_s']/m1['route_coverage'][k]['total_s'])
             for k,r in m0['route_coverage'].items()}
    axes=axis_summary(run,out)
    t0,p0,*_=poses_and_reference(baseline_run)
    t1,p1,*_=poses_and_reference(run)
    shared,i,j=np.intersect1d(t0,t1,return_indices=True)
    _,local_m,_,local_deg=delta(p1[j],p0[i])
    frontend_repeat=dict(old_states=len(t0),new_states=len(t1),same_stamp=len(shared),
                         local_position_m=stats(local_m),local_orientation_deg=stats(local_deg))
    write_json(out/'version_comparison.json',dict(common=common_stats(common),versions=version,regions=regions,
               axes=axes,frontend_repeat=frontend_repeat))
    plot(out,old,regions,common)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('run','out','viewer','old_evidence','old_run'):
        p.add_argument(k,type=Path)
    a=p.parse_args()
    compare(a.run,a.out,a.viewer,a.old_evidence,a.old_run)
