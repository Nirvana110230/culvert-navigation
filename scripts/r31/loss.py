"""从原始回包区分优化器、状态门控和有界恢复；全部计算在回放之后。"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from route_data import NS, Regions, delta, interpolate, poses_and_reference, read_csv, write_csv, write_json
from geometry import directional


def diagnose(run,out):
    with (run/"localization.jsonl").open(encoding="utf8") as f:
        events=[json.loads(l) for l in f]
    frames=[e for e in events if e["kind"]=="match"]
    accepted=[e for e in frames if e["accepted"]]
    anchor=accepted[-1]
    end=next((e for e in events if e["kind"]=="transition" and e["reason"]=="recovery_boundary"
              and e["monotonic_ns"]>anchor["monotonic_ns"]),None)
    if end is None:
        return
    ns,local,odom,rns,ref,lever=poses_and_reference(run)
    region=Regions(rns,ref)
    begin=anchor["stamp_ns"]
    origin=int(ns[0])
    chosen=[e for e in frames if begin-4*NS<=e["stamp_ns"]<=end["measurement_clock_ns"]+NS]
    post,ok=interpolate(rns,ref,[e["stamp_ns"] for e in chosen])
    rows=[]
    previous={}
    corr=np.asarray(anchor["T_map_W"])
    for frame,p,good in zip(chosen,post,ok):
        stamp=frame["stamp_ns"]
        loc=np.asarray(frame["local"])
        _,name,_,axis=region.label(stamp,p)
        candidates={c["id"]:c for c in frame["candidates"] if frame.get("quality_stamp_ns")==stamp}
        for key,r in frame["replies"].items():
            if r.get("T_target_source") is None:
                continue
            pose=np.asarray(r["T_target_source"])
            init=np.asarray(r["initial"])
            dif=pose[:3,3]-init[:3,3]
            prior=candidates.get(key,{})
            dprev,aprev=None,None
            if key in previous:
                lp,rp=previous[key]
                propagated=rp@np.linalg.inv(lp)@loc
                _,dd,_,aa=delta(pose[None],propagated[None])
                dprev,aprev=dd[0],aa[0]
            previous[key]=loc,pose
            _,err,yd,angle=delta(pose[None],p[None])
            reference_delta=pose[:3,3]-p[:3,3]
            rows.append(dict(stamp_ns=stamp,seconds=(stamp-origin)/NS,region=name,state=frame["state"],
                             published=frame["accepted"] and key==frame.get("candidate_id"),group_reason=frame["reason"],
                             candidate=key,worker_reason=r["reason"],converged=r["converged"],state_gate=prior.get("state_gate_reason"),
                             inlier=r.get("inlier_ratio"),rmse_m=r.get("rmse"),iterations=r.get("stages",{}).get("gicp",{}).get("iterations_executed"),
                             innovation_m=np.linalg.norm(dif),innovation_along_m=dif[:2]@axis if axis is not None else None,
                             innovation_lateral_m=dif[:2]@[-axis[1],axis[0]] if axis is not None else None,
                             actual_motion_residual_m=prior.get("motion_residual_m"),actual_motion_residual_deg=prior.get("motion_residual_deg"),
                             previous_candidate_prediction_residual_m=dprev,previous_candidate_prediction_residual_deg=aprev,
                             candidate_to_ref_m=err[0] if good else None,initiated_pose_to_ref_m=np.linalg.norm(init[:3,3]-p[:3,3]) if good else None,
                             candidate_to_ref_along_m=reference_delta[:2]@axis if good and axis is not None else None,
                             candidate_to_ref_lateral_m=reference_delta[:2]@[-axis[1],axis[0]] if good and axis is not None else None,
                             last_trusted_propagation_to_ref_m=np.linalg.norm((corr@loc)[:3,3]-p[:3,3]) if good else None,
                             candidate_to_ref_yaw_deg=yd[0] if good else None,
                             last_valid_stamp_ns=frame.get("last_valid_stamp_ns"),result_age_s=frame["result_age_s"],
                             elapsed_ms=frame["end_to_end_ms"],**directional(r,prior,axis)))
    write_csv(out/"loss_candidates.csv",rows)
    w=np.array([float(x["wall_monotonic_s"]) for x in read_csv(run/"source_states.csv")])
    idx=np.where((ns>=begin)&(ns<=end["measurement_clock_ns"])&(w<=end["monotonic_ns"]/NS))[0]
    l=local[idx]
    path=float(np.linalg.norm(np.diff(l[:,:3,3],axis=0),axis=1).sum())
    turn=float(np.rad2deg(Rotation.from_matrix(l[:-1,:3,:3].transpose(0,2,1)@l[1:,:3,:3]).magnitude()).sum())
    write_json(out/"terminal_loss.json",dict(last_trusted_stamp=begin,last_trusted_s=(begin-origin)/NS,
               final_loss_s=(end["measurement_clock_ns"]-origin)/NS,measured_since_trusted_s=(end["measurement_clock_ns"]-begin)/NS,
               wall_since_publication_s=(end["monotonic_ns"]-anchor["monotonic_ns"])/NS,
               source_pair_count_including_anchor=len(l),last_observed_source_s=(int(ns[idx[-1]])-origin)/NS,
               reconstructed_path_m=path,reconstructed_turn_deg=turn,
               max_source_stamp_gap_s=float(np.diff(ns[idx]).max()/NS),max_source_capture_gap_s=float(np.diff(w[idx]).max()),
               limits=dict(time_s=4.,path_m=1.5,turn_deg=40.,pair_gap_s=.85),
               method="Source pose and capture wall-time reconstruction. The state node and capture have distinct DDS callbacks.",
               after_boundary_submits=sum(e["kind"]=="submit" and e["monotonic_ns"]>end["monotonic_ns"] for e in events)))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    diagnose(a.run,a.out)
