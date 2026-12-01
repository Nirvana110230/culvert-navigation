"""从这次回放复取代表性扫描，核实点阵并重算扫描到冻结先验的几何距离。"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

from route_data import (MAP, NS, Regions, acute, apply, color_cloud, interpolate, pcd_xyz,
                        poses_and_reference, read, read_csv, write_csv, write_json)
from analyze import result_for
from collect import collect, SSH
from extended_figures import configure


def pick(run,out,frames):
    rows=read_csv(out/"trusted_comparison.csv")
    fset={int(x["stamp_ns"]) for x in read_csv(run/"freeze/frames.csv")}
    shared=[r for r in rows if int(r["stamp_ns"]) in fset]
    choices={}
    used=set()
    def take(tag,pool,key):
        candidates=[r for r in pool if int(r["stamp_ns"]) not in used]
        if candidates:
            r=max(candidates,key=key)
            stamp=int(r["stamp_ns"])
            choices[tag]=stamp
            used.add(stamp)
    for tag,region in [("upper","upper"),("lower_mid","lower_mid"),("return","lower_n")]:
        take(tag,[r for r in shared if r["region"]==region],lambda r:float(r["gicp_m"]))
    take("large_difference",shared,lambda r:float(r["gicp_m"]))
    take("main_improvement",[r for r in shared if r["region"]=="main"],
         lambda r:float(r["odom_m"])-float(r["gicp_m"]))
    matches=[r for r in read_csv(out/"all_matches.csv") if int(r["stamp_ns"]) in fset]
    end=max(int(r["stamp_ns"]) for r in rows)
    final_window=[r for r in matches if end-NS<=int(r["stamp_ns"])<=end+5*NS]
    if any(r["state"]=="LOST" for r in final_window):
        take("last_trusted",[r for r in final_window if r["accepted"]=="True"],lambda r:int(r["stamp_ns"]))
        take("loss_nonconvergence",[r for r in final_window if r["reason"]=="gicp_not_converged"],
             lambda r:int(r["stamp_ns"]))
        take("loss_motion_gate",[r for r in final_window if r["reason"]=="local_motion_disagreement" and r["innovation_m"]],
             lambda r:float(r["innovation_m"]))
    take("rejected",[r for r in matches if r["accepted"]=="False" and r["inlier"] and (
        frames[int(r["stamp_ns"])]["replies"]) and (r["state"] in ("DEGRADED","LOST","RECOVERING"))],
        lambda r:(r["state"]=="LOST",float(r["inlier"])))
    recovered=[float(r["start_s"]) for r in read_csv(out/"states.csv") if r["state"]=="TRACKING"]
    if len(recovered)>1:
        take("reconfirmed",[r for r in shared if any(0<=float(r["seconds"])-x<=2. for x in recovered[1:])],
             lambda r:float(r["innovation_m"]))
    if run.name.startswith("r32_"):
        # Pick a genuinely matched and frozen scan near each previously documented event.
        for tag,seconds in (("main_loss_window",732.9),("east_turn",1557.3),("lower_mid_revisit",1620.8)):
            take(tag,[r for r in matches if abs(float(r["seconds"])-seconds)<=6.],
                 lambda r:-abs(float(r["seconds"])-seconds))
        interrupted=[r for r in read_csv(out/"interruptions_new.csv") if r["recovered"]=="True"
                     and r["first_reason"]=="weak_longitudinal"]
        if interrupted:
            longest=max(interrupted,key=lambda r:float(r["duration_s"]))
            start,end=float(longest["start_s"]),float(longest["end_s"])
            take("weak_axis_gap",[r for r in matches if start-1.<=float(r["seconds"])<=end
                                  and r["reason"]=="weak_longitudinal"],lambda r:float(r["inlier"]))
            active=next(r for r in read_csv(out/"states.csv") if r["valid"]=="True" and float(r["start_s"])==end)
            stop=min(end+3.,float(active["end_s"]))
            take("after_weak_axis_gap",[r for r in shared if end<=float(r["seconds"])<stop],
                 lambda r:-abs(float(r["seconds"])-end))
            if "after_weak_axis_gap" not in choices:
                # 冻结采样和匹配调度相互独立。用恢复后有效区间内的首张冻存扫描展示已发布校正。
                origin=read(out/"metrics.json")["origin_ns"]
                scans=[t for t in fset if end<=(t-origin)/NS<stop and t not in frames]
                if scans:
                    choices["after_weak_axis_gap"]=min(scans)
    return choices,fset


def distances(tree,p):
    d=tree.query(p,k=1,workers=4)[0]
    return dict(p50_m=float(np.median(d)),p90_m=float(np.quantile(d,.9)),
                fraction_020=float(np.mean(d<=.2)),clipped_rms_030_m=float(np.sqrt(np.mean(np.minimum(d,.3)**2))))


def axial_returns(xyz,rotation,axis):
    if axis is None or len(xyz)<16:
        return np.zeros(len(xyz),dtype=bool)
    # 点集由原始扫描决定。用同一姿态旋转所有法向，跨假设比较时冻结这组点号。
    distances,idx=cKDTree(xyz).query(xyz,k=16,workers=4)
    patches=xyz[idx].astype(float)
    patches-=patches.mean(axis=1,keepdims=True)
    ev,V=np.linalg.eigh(patches.transpose(0,2,1)@patches)
    normals=V[:,:,0]@rotation.T
    return ((distances[:,-1]<.65) & (ev[:,0]<.13*ev[:,1]) & (ev[:,1]>.12*ev[:,2]) &
            (abs(normals[:,2])<.35) & (abs(normals[:,:2]@axis)>.80))


def run_cases(run,out,viewer):
    configure()
    with (run/"localization.jsonl").open(encoding="utf8") as f:
        frames={r["stamp_ns"]:r for line in f if (r:=json.loads(line))["kind"]=="match"}
    selected,frozen=pick(run,out,frames)
    n,local,odom,rns,ref,lever=poses_and_reference(run)
    regions=Regions(rns,ref)
    valid=[r for r in frames.values() if r["accepted"]]
    trusted_stamps=np.asarray([r["stamp_ns"] for r in valid])
    last=valid[-1]
    # 若冻结基线在途中失锁，为后续未发布位置保留真实扫描及诊断用传播位姿。
    if n[-1]-last["stamp_ns"]>30*NS:
        selected["just_after_loss"]=min(frozen,key=lambda t:abs(t-last["stamp_ns"]-6*NS))
        desired=[r for r in read_csv(out/"historical_191.csv") if r["historical_accepted"]=="True" and
                 r["continuous_supported"]=="False" and int(r["stamp_ns"])>last["stamp_ns"]]
        for reg in ("upper","lower_mid","lower_n"):
            subset=[r for r in desired if r["region"]==reg]
            if subset:
                target=int(max(subset,key=lambda r:float(r["historical_m"]))["stamp_ns"])
                stamp=min(frozen,key=lambda t:abs(t-target))
                if stamp not in selected.values():
                    at,covered=interpolate(rns,ref,[stamp])
                    actual=regions.label(stamp,at[0])[1] if covered[0] else reg
                    selected["unlocked_"+actual]=stamp
    if not selected:
        raise ValueError("no representative frozen scans")
    collect(run.name,run,[f"freeze/scans/{i}.pcd" for i in sorted(set(selected.values()))])
    late=sorted({v for tag,v in selected.items() if tag.startswith("unlocked_") or tag=="just_after_loss"})
    forensic={}
    if late:
        target=run/"forensic_probes.json"
        if not target.exists():
            setup="source /data/robot/livo_pgo_dev/candidate_z_20261128/env.sh && source /home/orangepi/culvert_navigation_ws/r3_20261129/install/local_setup.bash"
            cmd=f"{setup} && OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 python3 - {run.name} "+" ".join(map(str,late))
            data=subprocess.check_output([*SSH,cmd],input=Path(__file__).with_name("forensic_worker.py").read_bytes())
            write_json(target,json.loads(data))
        log=read(target)
        if log["baseline"]!=run.name or log["anchor_stamp"]!=last["stamp_ns"] or [r["stamp_ns"] for r in log["results"]]!=late:
            raise ValueError("forensic run does not match this selection")
        forensic={r["stamp_ns"]:r for r in log["results"]}
    points=pcd_xyz(MAP)
    tree=cKDTree(points)
    out_cases=viewer/"cases"
    out_cases.mkdir(exist_ok=True)
    summaries=[]
    profiles=[]
    figures=[]
    for tag,stamp in selected.items():
        j=np.searchsorted(n,stamp)
        if n[j]!=stamp:
            raise ValueError("missing exact local pose")
        retrospective,ok=interpolate(rns,ref,[stamp])
        if not ok[0]:
            continue
        post=retrospective[0]
        group,region,direction,axis=regions.label(stamp,post)
        frame=frames.get(stamp)
        raw=pcd_xyz(run/f"freeze/scans/{stamp}.pcd")
        xyz=np.ascontiguousarray(raw[::max(1,int(np.ceil(len(raw)/12000)))],dtype="<f4")
        digest=hashlib.sha256(xyz.tobytes()).hexdigest()
        poses=dict(entry_odom=odom[j],reference=post)
        case_dir=out_cases/tag
        case_dir.mkdir(exist_ok=True)
        support=None
        reply={}
        if frame is not None:
            if frame["scan_fingerprint"]!=digest or frame["submitted_points"]!=len(xyz):
                raise ValueError(f"not the original submitted points at {stamp}")
            key,reply,candidate=result_for(frame)
            poses["predicted"]=np.asarray(frame["predictions"][key])
            if reply.get("T_target_source") is not None:
                poses["gicp"]=np.asarray(reply["T_target_source"])
            if frame["accepted"] and not np.allclose(poses["gicp"],frame["T_map_source"],atol=1e-7,rtol=0):
                raise ValueError("wrong accepted candidate")
        elif tag=="after_weak_axis_gap":
            support=next(r for r in reversed(valid) if r["measurement_clock_ns"]<=stamp)
            poses["published_correction"]=np.asarray(support["T_map_W"])@local[j]
        else:
            previous=np.searchsorted(trusted_stamps,stamp,side="right")-1
            if previous>=0:
                poses["last_correction_diagnostic"]=np.asarray(valid[previous]["T_map_W"])@local[j]
        extra=forensic.get(stamp)
        if extra is not None:
            if digest!=extra["xyz_sha256"] or not np.allclose(extra["initial"],poses["last_correction_diagnostic"],atol=1e-6):
                raise ValueError("forensic point array or local propagation mismatch")
            if extra["reply"].get("T_target_source") is not None:
                poses["postrun_candidate"]=np.asarray(extra["reply"]["T_target_source"])
        sm=reply.get("submap") or (extra["reply"].get("submap",{}) if extra else {})
        crop_pose=poses.get("predicted",poses.get("published_correction",poses.get("last_correction_diagnostic",post)))
        center=np.asarray(sm.get("cache_center_m",crop_pose[:3,3]))
        radius=sm.get("effective_radius_m",9.)
        target=points[tree.query_ball_point(center,radius)]
        color_cloud(case_dir/"00_prior_local.pcd",[(target,(149,156,161))])
        cols=dict(entry_odom=(248,162,43),reference=(155,61,202),predicted=(0,171,191),
                  gicp=(242,60,57),published_correction=(31,118,141),
                  last_correction_diagnostic=(84,112,135),postrun_candidate=(13,120,69))
        s=dict(case=tag,region=region,seconds=(stamp-int(n[0]))/NS,stamp_ns=stamp,points=len(xyz),
               submitted_fingerprint_verified=frame is not None,xyz_sha256=digest,
               state=frame["state"] if frame else "LOST",reason=frame["reason"] if frame else "no_map_update",
               trusted=frame.get("accepted") if frame else False,local_target_points=len(target),
               target_center=center.tolist(),effective_radius_m=radius,source=f"freeze/scans/{stamp}.pcd",
               pose_metrics={},poses={},worker_inlier=reply.get("inlier_ratio"),worker_rmse_m=reply.get("rmse"))
        if support is not None:
            s.update(state="TRACKING",reason="propagated_published_correction",support_stamp_ns=support["stamp_ns"],
                     support_publication_ns=support["measurement_clock_ns"])
        if extra:
            s["postrun_worker"]={k:extra["reply"].get(k) for k in ("accepted","reason","rmse","inlier_ratio","correction_translation_m","elapsed_ms")}
        normal_pose=poses.get("gicp",poses.get("postrun_candidate",crop_pose))
        axial=axial_returns(xyz,normal_pose[:3,:3],axis)
        local_mask=np.linalg.norm(apply(crop_pose,xyz)-center,axis=1)<=radius
        s.update(axial_surface_points=int(axial.sum()),within_prior_crop_points=int(local_mask.sum()))
        for name,pose in poses.items():
            p=apply(pose,xyz)
            color_cloud(case_dir/f"{name}.pcd",[(p,cols[name])])
            s["pose_metrics"][name]=distances(tree,p)
            if axial.sum()>=16:
                s["pose_metrics"][name]["axial_surface_subset"]=distances(tree,p[axial])
            if local_mask.any():
                s["pose_metrics"][name]["same_local_subset"]=distances(tree,p[local_mask])
            s["pose_metrics"][name]["to_reference_m"]=float(np.linalg.norm(pose[:3,3]-post[:3,3]))
            s["poses"][name]=pose.tolist()
        if axis is not None and "gicp" in poses:
            p=apply(poses["gicp"],xyz)
            shift_ref=float((post[:2,3]-poses["gicp"][:2,3])@axis)
            for dx in np.unique(np.r_[np.arange(-2.5,2.51,.25),shift_ref]):
                shifted=p+np.r_[dx*axis,0.]
                d=tree.query(shifted,k=1,workers=4,distance_upper_bound=.3)[0]
                profiles.append(dict(case=tag,along_shift_m=float(dx),
                                     clipped_rms_030_m=float(np.sqrt(np.mean(np.minimum(.3,d)**2))),
                                     fraction_020=float(np.mean(d<=.2))))
            s["relative_reference_along_m"]=shift_ref
        figures.append((tag,s,target,xyz,poses,cols))
        summaries.append(s)
    write_json(out/"scan_cases.json",summaries)
    write_csv(out/"longitudinal_profiles.csv",profiles,("case","along_shift_m","clipped_rms_030_m","fraction_020"))
    fig,ax=plt.subplots(int(np.ceil(len(figures)/3)),3,figsize=(15,4.2*np.ceil(len(figures)/3)),
                        squeeze=False,layout="constrained")
    for a,(tag,s,target,xyz,poses,cols) in zip(ax.flat,figures):
        h=np.asarray(poses["reference"])[2,3]
        part=target[(target[:,2]>h-.3)&(target[:,2]<h+1.35)]
        a.scatter(*part[::3,:2].T,s=.75,color="#afb5b6",linewidths=0)
        for key,label in (("reference","后验"),("gicp","在线候选"),("published_correction","恢复后校正传播"),
                          ("last_correction_diagnostic","失锁后外推"),("postrun_candidate","事后试配")):
            if key in poses:
                p=apply(poses[key],xyz)
                p=p[(p[:,2]>h-.3)&(p[:,2]<h+1.35)]
                a.scatter(*p[::2,:2].T,s=1.4,color=np.array(cols[key])/255,label=label,alpha=.72,linewidths=0)
        c=np.asarray(s["target_center"])
        a.set(aspect="equal",xlim=(c[0]-7,c[0]+7),ylim=(c[1]-7,c[1]+7),
              title=f'{regions.title[s["region"]]}  ·  {s["seconds"]:.1f} s',xlabel="地图 X（m）",ylabel="地图 Y（m）")
        a.legend(fontsize=8,markerscale=3)
    for a in list(ax.flat)[len(figures):]:
        a.set_visible(False)
    fig.savefig(out/"05_scan_cases.png",dpi=150)
    plt.close(fig)
    if profiles:
        fig,ax=plt.subplots(figsize=(9,4.8),layout="constrained")
        for s in summaries:
            rows=[r for r in profiles if r["case"]==s["case"]]
            if rows:
                ax.plot([r["along_shift_m"] for r in rows],[r["clipped_rms_030_m"] for r in rows],marker=".",ms=3,
                        label=f'{regions.title[s["region"]]}  {s["seconds"]:.1f} s')
        ax.axvline(0,ls="--",lw=.8,color="#555")
        ax.set(xlabel="沿实测路段中轴平移（m），零点是本次 GICP 候选",ylabel="扫描到图近邻 RMS（m），0.30 m 截断",
               title="固定同一原始扫描和姿态，只改变沿廊位置")
        ax.legend(fontsize=8,ncol=2)
        fig.savefig(out/"06_longitudinal_profiles.png",dpi=160)
        plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("run","out","viewer"):
        p.add_argument(key,type=Path)
    a=p.parse_args()
    run_cases(a.run,a.out,a.viewer)
