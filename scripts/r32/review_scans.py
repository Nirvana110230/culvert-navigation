"""在同一张冻结扫描上比较各位姿，区分真实发布、同段插值、事后试配和结构后验。"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/r31'))
from route_data import (ARTIFACTS,MAP,NS,Regions,apply,color_cloud,delta,interpolate,matrices,pcd_xyz,
                        poses_and_reference,read,read_csv,write_csv,write_json)
from cases import axial_returns,distances
from collect import collect


def historical_probes(old_run,run,viewer,out,ref,prior,tree):
    ns,local,_,rns,rpose,_=ref
    old_ns,old_local,*_=poses_and_reference(old_run)
    st,trusted=matrices(viewer/'02_gicp_trusted.tum')
    st=np.array(st)
    blocks={int(r['stamp_ns']):int(r['block']) for r in read_csv(out/'trusted_comparison.csv')}
    regions=Regions(rns,rpose)
    probes=read(old_run/'forensic_probes.json')['results']
    available={int(r['stamp_ns']) for r in read_csv(run/'freeze/frames.csv')}
    shared=sorted({p['stamp_ns'] for p in probes} & available)
    collect(run.name,run,[f'freeze/scans/{t}.pcd' for t in shared])
    answer=[]
    for item in probes:
        t=item['stamp_ns']
        path=old_run/f'freeze/scans/{t}.pcd'
        raw=pcd_xyz(path)
        pts=np.ascontiguousarray(raw[::max(1,int(np.ceil(len(raw)/12000)))],dtype='<f4')
        assert hashlib.sha256(pts.tobytes()).hexdigest()==item['xyz_sha256']
        post,okr=interpolate(rns,rpose,[t])
        j=int(np.searchsorted(ns,t))
        jo=int(np.searchsorted(old_ns,t))
        row=dict(stamp_ns=t,seconds=(t-int(ns[0]))/NS,reference_available=bool(okr[0]),
                 old_worker_accepted=item['reply']['accepted'],old_worker_reason=item['reply']['reason'],
                 fingerprint=item['xyz_sha256'],r32_support='unavailable',r32_scan_identical=None)
        new_points=None
        if t in shared:
            new_points=pcd_xyz(run/f'freeze/scans/{t}.pcd')
            new_points=np.ascontiguousarray(new_points[::max(1,int(np.ceil(len(new_points)/12000)))],dtype='<f4')
            row['r32_scan_identical']=hashlib.sha256(new_points.tobytes()).hexdigest()==item['xyz_sha256']
        answer.append(row)
        if not okr[0] or jo==len(old_ns) or old_ns[jo]!=t:
            continue
        post=post[0]
        results={'reference':post,'old_probe':np.array(item['reply']['T_target_source']),
                 'old_prediction':np.array(item['initial'])}
        row['region']=regions.label(t,post)[1]
        i=int(np.searchsorted(st,t))
        if j<len(ns) and ns[j]==t:
            pos,rot=delta(local[j:j+1],old_local[jo:jo+1])[1::2]
            row.update(local_inter_run_m=float(pos[0]),local_inter_run_deg=float(rot[0]))
            if i<len(st) and st[i]==t:
                row['r32_support']='exact_trusted'
                results['r32']=trusted[i]
            elif 0<i<len(st) and blocks.get(st[i]) is not None and blocks[st[i]]==blocks.get(st[i-1]):
                estimate,supported=interpolate(st[i-1:i+1],trusted[i-1:i+1],[t],1.25)
                if supported[0]:
                    row.update(r32_support='interpolated_within_one_trusted_segment',
                               before_s=(t-int(st[i-1]))/NS,after_s=(int(st[i])-t)/NS)
                    results['r32']=estimate[0]
        colors={'reference':(155,61,202),'old_probe':(231,145,40),'old_prediction':(59,153,187),'r32':(216,58,51)}
        folder=viewer/'historical_probes'/str(t)
        folder.mkdir(parents=True,exist_ok=True)
        sub=prior[tree.query_ball_point(post[:3,3],10.)]
        color_cloud(folder/'local_map.pcd',[(sub,(149,156,161))])
        row['full_scan']={}
        for key,pose in results.items():
            actual=apply(pose,pts)
            color_cloud(folder/(key+'.pcd'),[(actual,colors[key])])
            row['full_scan'][key]=dict(**distances(tree,actual),to_ref_m=float(np.linalg.norm(pose[:3,3]-post[:3,3])))
        if new_points is not None and 'r32' in results:
            row['r32_scan']={key:distances(tree,apply(results[key],new_points)) for key in ('r32','reference')}
            color_cloud(folder/'r32_current_scan.pcd',[(apply(results['r32'],new_points),colors['r32'])])
    return answer


def metre_samples(run,out,viewer,old_run,ref,tree):
    # Use only original scanned points that were both submitted and saved. The
    # other accepted measurements remain in the denominator and error curves.
    full=[r for r in read_csv(out/'trusted_comparison.csv') if float(r['gicp_m'])>1.]
    frozen={int(r['stamp_ns']) for r in read_csv(run/'freeze/frames.csv')}
    targets={int(r['stamp_ns']):r for r in full}
    overlap=sorted(set(targets)&frozen)
    ns,_,_,rns,rpose,_=ref
    regions=Regions(rns,rpose)
    result=[]
    if targets:
        collect(run.name,run,[f'freeze/scans/{t}.pcd' for t in sorted(overlap)])
        with (run/'localization.jsonl').open() as f:
            accepted={r['stamp_ns']:r for l in f if (r:=json.loads(l))['kind']=='match' and
                      r['accepted'] and r['stamp_ns'] in targets}
        for t,r in sorted(targets.items()):
            post,supported=interpolate(rns,rpose,[t])
            assert supported[0] and t in accepted
            post=post[0]
            row=accepted[t]
            pose=np.array(row['T_map_source'])
            # The recorder freezes one scan per bin. Old forensic extractions
            # can fill another bin phase only on an exact submitted XYZ digest.
            for source in (run/'freeze/scans',ARTIFACTS/'diagnostic_source',old_run.parent/'room_peaks_source'):
                file=source/f'{t}.pcd'
                if not file.is_file():
                    continue
                points=pcd_xyz(file)
                pts=np.ascontiguousarray(points[::max(1,int(np.ceil(len(points)/12000)))],dtype='<f4')
                if hashlib.sha256(pts.tobytes()).hexdigest()==row['scan_fingerprint']:
                    break
            else:
                continue
            axis=regions.label(t,post)[3]
            axial=axial_returns(pts,pose[:3,:3],axis)
            item=dict(stamp_ns=t,seconds=(t-int(ns[0]))/NS,region=r['region'],online_region=r['online_region'],
                      position_ref_m=float(r['gicp_m']),along_m=r['along_m'],lateral_m=r['lateral_m'],
                      axial_points=int(axial.sum()),source=source.name,exact_xyz_sha256=row['scan_fingerprint'])
            folder=viewer/'metre_peaks'/str(t)
            folder.mkdir(parents=True,exist_ok=True)
            ids=tree.query_ball_point(pose[:3,3],8.)
            color_cloud(folder/'prior.pcd',[(tree.data[ids],(149,156,161))])
            for version,transform in [('online',pose),('post',post)]:
                p=apply(transform,pts)
                color_cloud(folder/(version+'.pcd'),[(p,(242,60,57) if version=='online' else (155,61,202))])
                scores=distances(tree,p)
                item.update({version+'_'+k:v for k,v in scores.items()})
                if axial.sum()>=16:
                    item[version+'_axial_p90_m']=distances(tree,p[axial])['p90_m']
            result.append(item)
    write_csv(out/'metre_scan_review.csv',result,fields=list(dict.fromkeys(
        k for r in result for k in r)) or ['stamp_ns','region','position_ref_m'])
    return dict(total_trusted_over1=len(full),exact_scan_audits=len(result),
                by_region={k:dict(total=sum(r['region']==k for r in full),
                    audited=sum(r['region']==k for r in result),
                    online_p90_lower=sum(r['online_p90_m']<r['post_p90_m'] for r in result if r['region']==k),
                    online_trimmed_rms_lower=sum(r['online_clipped_rms_030_m']<r['post_clipped_rms_030_m']
                                                for r in result if r['region']==k))
                           for k in sorted({r['region'] for r in full})})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('run','out','viewer','old_run'):
        parser.add_argument(key,type=Path)
    a=parser.parse_args()
    reference=poses_and_reference(a.run)
    prior=pcd_xyz(MAP)
    tree=cKDTree(prior)
    report=dict(metre=metre_samples(a.run,a.out,a.viewer,a.old_run,reference,tree),historical_probes=historical_probes(
        a.old_run,a.run,a.viewer,a.out,reference,prior,tree))
    write_json(a.out/'same_scan_review.json',report)
